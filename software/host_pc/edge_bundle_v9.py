"""TRAIN trial: binocular cuboid refit with local contrast as nuisance parameters.
Use original pixel centres, all projected occluding edges, independent grayscale
levels in each camera, and a single rigid object. Does not create depth.
"""
import numpy as np
import cv2
from rigid_kernels_v9 import project_jacobian,edge_integrals
from outline_statistics_v9 import _strips
from plane_model_v7 import mad

KEYS=("fx","fy","cx","cy","baseline_mm","d_cx")


def geometry(m,cam):
    n=np.asarray(m["plane_n"],float)
    b=float(m["plane_d"])
    q=np.r_[m["center_table_mm"],m["yaw_rad"],m["dims_xy_mm"],m["H_mm"]]
    c=tuple(float(cam[k]) for k in KEYS)
    if (q.shape!=(6,) or n.shape!=(3,) or not np.isfinite(np.r_[q,n,b,c]).all() or
        min(q[3:])<=3 or abs(np.linalg.norm(n)-1.)>1.e-4 or
        abs(n[0])>=.99 or b<=q[5] or min(c[0],c[1],c[4])<=0):
        raise ValueError("invalid_geometry")
    ex=np.cross(n,[1.,0.,0.])
    ex/=np.linalg.norm(ex)
    return q,(n,b,np.column_stack((ex,np.cross(n,ex))),c)


def edge_pixels(image,uv):
    """Cover each sensor pixel once, including neighborhoods of visible corners."""
    h,w=image.shape
    if np.any(uv<3) or np.any(uv>=[w-4,h-4]):raise ValueError("truncated")
    hull=cv2.convexHull(uv.astype("f"),returnPoints=False).ravel()
    if len(hull)<4:raise ValueError("no_hull")
    xy=np.concatenate([pts for pts,_,_ in _strips(uv,hull,image.shape)]).reshape(-1,2)
    ids=np.unique(xy[:,0]+w*xy[:,1])
    coords=np.column_stack((ids%w,ids//w))
    a=uv[hull]
    v=np.roll(a,-1,axis=0)-a
    length=np.linalg.norm(v,axis=1)
    if np.min(length)<.10:raise ValueError("tangent")
    t=v/length[:,None]
    normal=np.column_stack((-t[:,1],t[:,0]))
    sides=coords@normal.T-(a*normal).sum(1)
    edge=sides.argmin(1)
    signed=sides.min(1)
    u=np.sum(t[edge]*(coords-a[edge]),axis=1)/length[edge]
    bins=np.maximum(1,np.rint(length/12).astype(int))
    segment=np.floor(bins[edge]*np.clip(u,0,.9999999)).astype(int)
    _,group=np.unique(np.r_[0,np.cumsum(bins)][edge]+segment,return_inverse=True)
    val=image[coords[:,1],coords[:,0]].astype(float)
    inside=signed>=2.25
    outside=signed<=-2.25
    if min(inside.sum(),outside.sum())<16:raise ValueError("too_small")
    center=np.array([np.median(val[s]) for s in (outside,inside)])
    if abs(center[1]-center[0])<9:raise ValueError("low_contrast")
    # Each segment is anchored by robust neighboring inner/outer edge samples.
    # Sparse edges borrow their own side's pooled estimate, then the whole object.
    floor=[]
    for k,sel in enumerate((outside,inside)):
        mu=np.full(len(hull),center[k])
        for i in range(len(hull)):
            samples=val[(edge==i)&sel]
            if len(samples)>=6:mu[i]=np.median(samples)
        _,first=np.unique(group,return_index=True)
        floor.append(mu[edge[first]])
    anchor=np.column_stack(floor)
    scale=max(2.,.5*(mad(val[inside]-anchor[group[inside],1])+mad(val[outside]-anchor[group[outside],0])))
    return dict(xy=coords,hull=hull,val=val,anchor=anchor,group=group,scale=scale,edge=edge)


def coverage(points,uv,j,sigma):
    a,g,t,normal,z=edge_integrals(points,uv,sigma)
    move=np.einsum("ij,ijk->ik",normal,j)
    other=np.einsum("ij,ijk->ik",normal,np.roll(j,-1,axis=0))
    jac=np.column_stack((-(g*(1.-t))@move-(g*t)@other,-np.sum(z*g,axis=1)))
    return a,jac


def solve_lights(a,v,g,hint,w,prior):
    """Eliminate the two nuisance levels of each segment by a 2x2 solve."""
    count=len(hint)
    b=1.-a
    def by(x):return np.bincount(g,weights=x,minlength=count)
    bb=by(w*b*b)+prior
    aa=by(w*a*a)+prior
    ab=by(w*a*b)
    l=by(w*b*v)+prior*hint[:,0]
    r=by(w*a*v)+prior*hint[:,1]
    det=bb*aa-ab*ab
    if np.min(det)<=0:raise ValueError("singular_contrast")
    inv=np.stack((aa,-ab,-ab,bb),axis=1).reshape(-1,2,2)/det[:,None,None]
    return (inv@np.stack((l,r),axis=1)[:,:,None])[:,:,0],inv


def normal_equations(d,q,scene,eye,sigma):
    uv,j=project_jacobian(q,*scene,eye)
    k=d["hull"]
    a,jac=coverage(d["xy"],uv[k],j[k],sigma)
    v,g,anchor=d["val"],d["group"],d["anchor"]
    s=float(d["scale"])
    prior=2.
    w=np.ones(len(v))
    # Student-like Cauchy influence suppresses logos, scratches, and isolated hot pixels.
    for _ in range(4):
        levels,inv=solve_lights(a,v,g,anchor,w,prior)
        base=levels[g,0]
        slope=levels[g,1]-base
        error=base+a*slope-v
        w=1./(1.+(error/(2.5*s))**2)
    val=.5*((2.5**2)*np.log1p((error/(2.5*s))**2).sum()+prior*np.sum((levels-anchor)**2)/(s*s))
    J=jac*slope[:,None]
    grad=J.T@(w*error)
    full=J.T@(w[:,None]*J)
    # Schur complement. Treating fitted illumination as known is too optimistic.
    cross=np.zeros((len(levels),2,7))
    for p,col in enumerate((1.-a,a)):
        for i in range(7):
            cross[:,p,i]=np.bincount(g,weights=J[:,i]*(w*col),minlength=len(levels))
    full-=np.einsum("nai,naj->ij",cross,inv@cross)
    return val,grad/(s*s),full/(s*s)


def optical(images,cam,m):
    """Numerical trial only. An accepted, original stereo solution is still required by the station."""
    q,scene=geometry(m,cam)
    if len(images)!=2 or images[0].shape!=images[1].shape or any(im.ndim!=2 or im.dtype!=np.uint8 for im in images):
        raise ValueError("shape")
    n,b,basis,c=scene
    fit=m["fit"]
    blur=float(fit.get("statistics",{}).get("sigma",.85))
    if not .45<blur<1.65:raise ValueError("blur")
    patches=[edge_pixels(im,project_jacobian(q,*scene,e)[0]) for e,im in enumerate(images)]
    resolution=np.linalg.norm([q[0],q[1],b-q[5]*.5])/c[0]
    scale=np.r_[resolution,resolution,resolution/max(q[3:]),resolution,resolution,resolution,.22]
    al=fit.get("alignment",{})
    sigma=al.get("sigma_mm")
    roof=al.get("height")
    anchored=bool(al.get("used") or (sigma and roof and sigma<.05*q[5] and abs(roof-q[5])<3*sigma))
    prior=np.array([2.,2.,1.5,4.,4.,4.,1.])**-2
    origin=np.r_[q,blur]
    def evaluate(x):
        p=origin+scale*x
        if not (.44<p[6]<1.7 and min(p[3:6])>3 and p[5]<b):raise ValueError("bounds")
        eyes=[];hess=np.zeros((7,7));grad=np.zeros(7)
        for eye,d in enumerate(patches):
            v,g,h=normal_equations(d,p[:6],scene,eye,p[6])
            eyes.append(v);grad+=g;hess+=h
        loss=sum(eyes)/3.
        H=hess*(scale[:,None]*scale)/3
        G=grad*scale/3
        info=H.copy()
        if anchored:
            u=max(.025,float(sigma))
            err=(p[5]-roof)/u
            loss+=.5*err**2
            G[5]+=err*scale[5]/u
            H[5,5]+=(scale[5]/u)**2
            info[5,5]+=(scale[5]/u)**2
        info[6,6]+=prior[6]
        return (loss+.5*np.dot(x,prior*x),np.array(eyes),G+prior*x,H+np.diag(prior),info)
    x=np.zeros(7)
    state=evaluate(x)
    init=state[1]
    damp=.01
    for step in range(18):
        value,_,g,H,_=state
        update=np.linalg.solve(H+np.diag(np.maximum(np.diag(H),.01)*damp),-g)
        if not np.isfinite(update).all():raise ValueError("invalid_update")
        update/=max(1.,max(abs(update)))
        nxt=x+update
        try:new=evaluate(nxt)
        except ValueError:
            damp*=6
            continue
        if new[0]<value:
            state=new
            x=nxt
            damp=max(.00005,damp/3)
            if np.linalg.norm(update)<.0005 or value-new[0]<1.e-7:break
        else:
            damp*=6
            if damp>1000:break
    p=origin+x*scale
    if np.max(abs(x))>3:raise ValueError("large_motion")
    for eye,d in enumerate(patches):
        now=project_jacobian(p[:6],*scene,eye)[0]
        hull=cv2.convexHull(now.astype("f"),returnPoints=False).ravel()
        if set(hull)!=set(d["hull"]):raise ValueError("occlusion_changed")
        if np.any(now<2) or np.any(now>np.array(images[0].shape[::-1])-3):raise ValueError("clipped")
    info=state[4]
    weight=np.zeros((4,7))
    for i,j in enumerate([3,4,5] if p[3]>=p[4] else [4,3,5]):weight[i,j]=scale[j]/p[j]
    weight[3]=weight[:3].sum(axis=0)
    var=np.diag(weight@np.linalg.solve(info,weight.T))
    if np.min(var)<=0 or not np.isfinite(var).all():raise ValueError("insufficient_texture")
    return p[:6],dict(blur=float(p[6]),gain=(init-state[1]).tolist(),iterations=step+1,
        anchored=anchored,shift=x.tolist(),sigma_pct=(np.sqrt(var)*100.).tolist(),
        pixels=[len(patch["xy"]) for patch in patches],segments=[len(patch["anchor"]) for patch in patches])
