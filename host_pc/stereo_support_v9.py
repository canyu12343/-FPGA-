"""Block-normalized, two-eye optical registration of observed support pixels.

Disparity stays on the original raster. Only a three-parameter plane and a
common vertical registration residual are estimated. Per-block brightness
coefficients are nuisance parameters, removed by a Schur complement.
"""
import numpy as np
import cv2
from desk_registration_v9 import sites
from distributed_desk_v9 import take
from plane_model_v7 import mad
from tangent_cuboid_v9 import base


def residualize(a,t,u,weight,group):
    """Remove weighted block means and a local affine exposure term.

    a has columns (brightness difference, d/d[p0,p1,p2,vertical]). A block's
    slope is shrunk towards zero when texture is at the noise floor.
    """
    binc=lambda q:np.bincount(group,weights=q,minlength=24)
    count=binc(weight)
    mean=np.column_stack([binc(col*weight) for col in a.T])/np.maximum(count[:,None],1.e-8)
    r=a-mean[group]
    x=t-(binc(t*weight)/np.maximum(count,1.e-8))[group]
    basis=x*weight
    slopes=np.column_stack([binc(col*basis) for col in r.T])/(binc(x*basis)+u*count+1.e-8)[:,None]
    return r-x[:,None]*slopes[group],count


def observe(images,xy,rays,k,cam,state,group):
    fx,fy,_,_,_,dcx=cam
    p=state[:3]
    dy=state[3]
    denom=2.-p[0]/fx
    if denom<1 or not abs(dy)<.8:raise ValueError("desk_coordinates")
    dx=(rays@p+dcx-k-.5*dy*p[1]/fy)/denom
    l,lx,ly=take(images[0],xy[0],dx,-dy*.5)
    r,rx,ry=take(images[1],xy[1],-dx,dy*.5)
    sl,sr=l.std(),r.std()
    if min(sl,sr)<3.:raise ValueError("desk_contrast")
    gain=float(np.clip(sl/sr,.65,1.55))
    mids=rays.copy()
    mids[:,0]+=dx/fx
    mids[:,1]-=.5*dy/fy
    j=np.column_stack((mids,np.full(len(l),-.5*p[1]/fy)))*((lx+gain*rx)/denom)[:,None]
    j[:,3]-=(ly+gain*ry)*.5
    # Intensity sum is nearly orthogonal to the residual for equal eye noise.
    signal=(l+gain*r)*.5
    a=np.column_stack((l-gain*r,j))
    norm=np.ones(len(l))
    fit,count=residualize(a,signal,6.,norm,group)
    for _ in range(2):
        sigma=max(1.,float(mad(fit[:,0])))
        norm=1./(1.+(fit[:,0]/(2.5*sigma))**2)
        fit,count=residualize(a,signal,6.,norm,group)
    residual=fit[:,0]
    J=fit[:,1:]
    H=J.T@(J*norm[:,None])
    if not np.isfinite(H).all() or np.linalg.cond(H)>1.e6:raise ValueError("desk_rank")
    inv=np.linalg.inv(H)
    scores=J*(residual*norm)[:,None]
    shift=-inv@scores.sum(0)
    return shift,inv,scores,sigma,np.corrcoef(l,r)[0,1],count


def register(images,q6,c,scene,noise,poly,nmax=12288):
    n,b,basis,cam=scene
    fx,fy,cx,cy,B,dcx=cam
    fb=fx*B
    p0=-n*fb/b
    y,x,rays,k,groups,measured=sites(q6,c,cam,p0,noise,np.asarray(poly),nmax=nmax)
    w=q6.shape[1]
    if min(x.min(),(x-k).min())<6 or max(x.max(),(x-k).max())>=w-6:raise ValueError("outside_desk")
    xy=tuple((y*w+i)[:,None]+np.arange(-6,7) for i in (x,x-k))
    # Both exposures get the same low-pass before the subpixel derivative.
    # High frequencies from read noise and RGB565 steps otherwise drive
    # registration toward the offsets favoured by the interpolation filter.
    # This is confined to desk pose. Neither Q6 nor the box edges are blurred.
    work=[cv2.GaussianBlur(im.astype("f"),(9,9),1.05) for im in images]
    state=np.r_[p0,0.]
    init=rays@p0
    limit=np.maximum(.025*init,max(5.*noise,.12))
    for i in range(18):
        step,inv,scores,sigma,corr,count=observe(work,xy,rays,k,cam,state,groups)
        if max(abs(rays@step[:3]).max(),abs(step[3]))<.00015:break
        state+=step
        if not np.isfinite(state).all() or abs(state[3])>.65 or np.max(abs(rays@state[:3]-init)/limit)>1:
            raise ValueError("optical_desk_changed")
    else:raise ValueError("no_optical_convergence")
    blocks=int(np.sum(count>=12))
    if blocks<6:raise ValueError("few_support_blocks")
    gl=np.array([np.bincount(groups,weights=z,minlength=24) for z in scores.T]).T
    influence=gl@inv
    cov=influence.T@influence*blocks/(blocks-1.)
    formal=inv*sigma**2
    p=state[:3]
    length=np.linalg.norm(p)
    new_n=-p/length
    last=p+step[:3]
    delta=np.degrees(np.arccos(np.clip((-last/np.linalg.norm(last))@new_n,-1.,1.)))
    new_b=fb/length
    angle=np.degrees(np.arccos(np.clip(n@new_n,-1.,1.)))
    if angle>1.5 or abs(new_n[0])>=.99:raise ValueError("large_desk_change")
    select=np.column_stack(((poly[:,0]-cx)/fx,(poly[:,1]-cy)/fy,np.ones(len(poly))))
    residual=abs(rays@p-measured)
    support=np.mean(residual<=max(4.*noise,.08))
    if np.median(residual)>max(3.*noise,.08) or support<.65:raise ValueError("desk_conflict")
    normal_jac=(np.eye(3)-np.outer(new_n,new_n))/length
    def sensitivity(v):
        return (np.sqrt(np.max(np.sum((select@v[:3,:3])*select,axis=1))),
                np.degrees(np.sqrt(np.trace(normal_jac@v[:3,:3]@normal_jac.T))),
                np.sqrt(v[3,3]))
    scale,tilt,vertical=np.maximum(sensitivity(cov),sensitivity(formal))
    if (not np.isfinite([length,corr,sigma,scale,tilt,vertical]).all() or
            min(scale,tilt,vertical)<=0 or corr<.65):raise ValueError("desk_information")
    axis=np.cross(new_n,[1.,0.,0.]);axis/=np.linalg.norm(axis)
    corrected=(new_n,float(new_b),np.column_stack((axis,np.cross(new_n,axis))),cam)
    return corrected,dict(samples=len(x),regions=blocks,movement_deg=float(angle),shift_y_px=float(state[3]),
          sigma_angle_deg=float(tilt),sigma_px=float(scale),sigma_y_px=float(vertical),support=float(support),
          error_px=float(np.median(residual)),correlation=float(corr),iterations=i+1,
          last_update_deg=float(delta),gain_residual=float(sigma),
          influence_max_px=float(np.max(abs(select@influence[:,:3].T))))


def localize(images,q6,c,cam,loc,nmax=12288):
    if not loc["found"]:raise ValueError("no_occupancy")
    observed=(loc["n"],loc["plane_d"],loc["sigma"])
    scene,noise=base(q6,c,cam,observed)
    x,y,X,Y=loc["box"]
    poly=np.array([[x,y],[x,Y],[X,y],[X,Y]],float)
    updated,stats=register(images,q6,c,scene,noise,poly,nmax)
    return updated,stats,noise

