"""Experimental local stereo registration of a *measured* support plane.

One affine disparity field already constrained by trusted FPGA Q6 determines
three scalars for the support. A fourth, global vertical residual is measured,
never applied to the Q6 raster. Coordinates are in pixels and mm.
"""
import numpy as np
import cv2
from plane_model_v7 import mad
from rigid_kernels_v9 import project_jacobian
from silhouette_v71 import rot
from udp_contest_v9 import reliable


def kernel(shift,radius):
    """Blackman windowed sinc and derivative of the normalized kernel."""
    t=np.asarray(shift)[...,None]-np.arange(-radius,radius+1)
    w=np.pi/radius
    a=t*w
    window=.42+.5*np.cos(a)+.08*np.cos(2*a)
    dw=-w*(.5*np.sin(a)+.16*np.sin(2*a))
    sinc=np.sinc(t)
    ds=np.divide(np.cos(np.pi*t)-sinc,t,out=np.zeros_like(t),where=np.abs(t)>1e-8)
    good=np.abs(t)<radius
    k=window*sinc*good
    dk=(ds*window+dw*sinc)*good
    total=k.sum(-1,keepdims=True)
    k=k/total
    return k,(dk-k*dk.sum(-1,keepdims=True))/total


def patch(image,y,x,rx=6,ry=4):
    return image[y[:,None,None]+np.arange(-ry,ry+1)[:,None],
                 x[:,None,None]+np.arange(-rx,rx+1)].astype(np.float64)


def sample(tile,s,t):
    wy,dy=kernel(t,tile.shape[1]//2)
    wx,dx=kernel(s,tile.shape[2]//2)
    rows=np.einsum("ijk,j->ik",tile,wy)
    g=np.einsum("ijk,j->ik",tile,dy)
    return np.sum(rows*wx,1),np.sum(rows*dx,1),np.sum(g*wx,1)


def stereo(tiles,xy,k,cam,par):
    # Left (x+s, y-e/2), right (x-k-s, y+e/2), hence
    # k+2s = p.[(x+s-cx)/fx,(y-e/2-cy)/fy,1] + dcx.
    fx,fy,_,_,_,dcx=cam
    p=par[:3]
    e=par[3]
    den=2.-p[0]/fx
    if den<1.:raise ValueError("ill_conditioned_warp")
    s=(xy@p+dcx-k-.5*e*p[1]/fy)/den
    if np.max(np.abs(s))>1.5 or abs(e)>.75:raise ValueError("warp_bound")
    L,lx,ly=sample(tiles[0],s,-.5*e)
    R,rx,ry=sample(tiles[1],-s,.5*e)
    rays=xy.copy()
    rays[:,0]+=s/fx
    rays[:,1]-=.5*e/fy
    shift=np.column_stack((rays,np.full(len(rays),-.5*p[1]/fy)))/den
    jl=lx[:,None]*shift
    jr=-rx[:,None]*shift
    jl[:,3]-=.5*ly
    jr[:,3]+=.5*ry
    return L,R,jl,jr


def sites(q6,c,cam,p,noise,poly,nmax=2400):
    fx,fy,cx,cy,fb0,dcx=cam
    h,w=q6.shape
    v,u=np.ogrid[:h,:w]
    desk=(u-cx)*(p[0]/fx)+(v-cy)*(p[1]/fy)+p[2]
    raw=q6.astype(float)/64.-dcx
    keep=reliable(q6,c)&(desk>fx*fb0/12000)&(desk<fx*fb0/120)
    # Generous range only around the measured plane. Suppress unsupported holes and boundaries.
    keep&=abs(raw-desk)<np.maximum(.025*desk,max(.12,5.*noise))
    region=np.zeros((h,w),"u1")
    cv2.fillConvexPoly(region,cv2.convexHull(np.rint(poly*16).astype("i")),1,shift=4)
    outside=cv2.dilate(region,np.ones((25,25),"u1"))==0
    core=cv2.erode(keep.astype("u1"),np.ones((3,3),"u1"))!=0
    ok=core&outside&(v>=5)&(v<h-5)&(u>=7)&(u<w-7)&(u-desk-dcx>=7)&(u-desk-dcx<w-7)
    y,x=np.nonzero(ok)
    if len(y)<500:raise ValueError("sparse_desk")
    # Deterministic phase-independent spatial sampling: one per small cell
    # then spread the retained cells over the full set of support rows.
    tile=max(3,int(np.sqrt(len(y)/nmax)))
    grid=(y//tile)*(w+1)+x//tile
    distance=(x%tile-tile//2)**2+(y%tile-tile//2)**2
    order=np.lexsort((distance,grid))
    idx=order[np.r_[True,np.diff(grid[order])!=0]]
    idx=idx[np.linspace(0,len(idx)-1,min(nmax,len(idx)),dtype=int)]
    y,x=y[idx],x[idx]
    if len(y)<240 or np.ptp(y)<h*.20 or np.ptp(x)<w*.30:raise ValueError("unbalanced_desk")
    rays=np.column_stack(((x-cx)/fx,(y-cy)/fy,np.ones(len(x))))
    ref=rays@p
    k=np.rint(ref+dcx).astype(int)
    group=(y*4//h)*6+x*6//w
    return y,x,rays,k,group,raw[y,x]


def optical(tiles,rays,k,cam,z):
    L,R,jl,jr=stereo(tiles,rays,k,cam,z)
    rms=R.std()
    if min(rms,L.std())<3.:raise ValueError("plain_support")
    gain=float(np.clip(L.std()/rms,.65,1.55))
    residual=L-gain*R
    res=residual-np.median(residual)
    sigma=max(.8,float(mad(res)))
    weight=1/(1+(res/(2.5*sigma))**2)
    F=np.column_stack((jl-gain*jr,np.ones(len(L)),R-R.mean()))
    H=F.T@(F*weight[:,None])
    if np.linalg.cond(H)>1.e7:raise ValueError("unstable_desk")
    inv=np.linalg.inv(H)
    step=-(inv@(F.T@(res*weight)))
    return step[:4],dict(res=res,weight=weight,F=F,sig=sigma,inv=inv,gain=gain,
                         corr=float(np.corrcoef(L,R)[0,1]))


def register(images,q6,conf,scene,q,noise):
    n,b,basis,cam=scene
    fx,fy,cx,cy,B,dcx=cam
    fb=fx*B
    start=-n*fb/b
    poly=project_jacobian(q,*scene,0)[0]
    y,x,rays,k,group,obs=sites(q6,conf,cam,start,noise,poly)
    if len(images)!=2 or any(im.shape!=q6.shape or im.dtype!=np.uint8 for im in images):
        raise ValueError("invalid_image")
    tiles=patch(images[0],y,x),patch(images[1],y,x-k)
    z=np.r_[start,0.]
    ref=rays@start
    scale=np.maximum(max(.12,5.*noise),.025*ref)
    for i in range(8):
        step,diag=optical(tiles,rays,k,cam,z)
        if not np.isfinite(step).all():raise ValueError("bad_gradient")
        z+=step
        if np.max(abs(rays@z[:3]-ref)/scale)>1 or abs(z[3])>.65:raise ValueError("desk_conflict")
        motion=max(np.max(np.abs(rays@step[:3])),abs(step[3]))
        if motion<.0004:break
    if motion>.004 or diag["corr"]<.75:raise ValueError("unreliable_alignment")
    newp=z[:3]
    n1=-newp/np.linalg.norm(newp)
    b1=fb/np.linalg.norm(newp)
    angle=float(np.degrees(np.arccos(np.clip(n@n1,-1,1))))
    if angle>1.5 or b1<=q[5] or abs(n1[0])>=.99:raise ValueError("unstable_normal")
    # Spatial score sandwich: a textured patch is not N independent disparity measurements.
    blocks,idx=np.unique(group,return_inverse=True)
    if len(blocks)<6:raise ValueError("insufficient_regions")
    residual=diag["res"]
    F=diag["F"]
    w=diag["weight"]
    score=np.zeros((len(blocks),6))
    np.add.at(score,idx,F*(w*residual)[:,None])
    inv=diag["inv"]
    local=(score@inv)[:,:4]
    cov=local.T@local
    formal=inv[:4,:4]*diag["sig"]**2
    corners=np.column_stack(((poly[:,0]-cx)/fx,(poly[:,1]-cy)/fy,np.ones(len(poly))))
    sigma=max(float(np.sqrt(np.max(np.sum((corners@c[:3,:3])*corners,axis=1)))) for c in (cov,formal))
    pred=rays@newp
    err=float(np.median(abs(obs-pred)))
    support=float(np.mean(abs(obs-pred)<=max(4*noise,.08)))
    if support<.65 or err>max(3*noise,.08):raise ValueError("no_measured_support")
    if not np.isfinite([sigma,b1,angle,z[3],diag["corr"]]).all():raise ValueError("nonfinite")
    ax=np.cross(n1,[1.,0.,0.])
    ax/=np.linalg.norm(ax)
    basis1=np.column_stack((ax,np.cross(n1,ax)))
    return (n1,b1,basis1,cam),dict(samples=len(x),regions=len(blocks),shift_y_px=float(z[3]),
         movement_deg=angle,error_px=err,correlation=diag["corr"],iterations=i+1,support=support,
         sigma_px=sigma,original_median_px=float(np.median(abs(obs-ref))),
         maximum_change_px=float(np.max(abs(corners@(newp-start)))))


def transport(q,scene,new):
    """Reintersect the base-center ray and tangent direction with the refined support."""
    n,b,basis,_=scene
    n1,b1,basis1,_=new
    base=basis@q[:2]-n*b
    factor=-b1/(base@n1)
    axis=basis@rot(q[2])[:,0]
    tangent=axis-base*((axis@n1)/(base@n1))
    x,y=tangent@basis1
    if not .95<factor<1.05 or min(np.hypot(x,y),b1-q[5])<.1:raise ValueError("near_horizon")
    return np.r_[factor*(base@basis1),np.arctan2(y,x),q[3:]*factor]
