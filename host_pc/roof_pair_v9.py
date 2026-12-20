"""Observe the height of a texture-bearing plane parallel to the measured desk.

Only a single scale parameter is estimated, from two original images inside
the projected roof supported by the trusted FPGA disparity. The estimator
does not generate a disparity map, interpolate invalid points or use a known
size, target distance, exposure ratio, pitch, scene ID, or rendered masks.
"""
import cv2
import numpy as np
from desk_registration_v9 import patch,stereo
from rigid_kernels_v9 import project_jacobian
from udp_contest_v9 import reliable
from plane_model_v7 import mad


def sites(q6,conf,q,scene,noise,blur):
    n,b,basis,cam=scene
    h,w=q6.shape
    fx,fy,cx,cy,B,dcx=cam
    p=-n*(fx*B/b)
    poly=project_jacobian(q,*scene,0)[0][1::2]
    lo=np.maximum(0,np.floor(poly.min(0)).astype(int)-3)
    hi=np.minimum([w,h],np.ceil(poly.max(0)).astype(int)+4)
    if min(hi-lo)<9:raise ValueError("small_roof")
    tile=np.zeros((hi[1]-lo[1],hi[0]-lo[0]),"u1")
    cv2.fillConvexPoly(tile,cv2.convexHull(np.rint((poly-lo)*16).astype("i")),1,shift=4)
    depth=cv2.distanceTransform(tile,cv2.DIST_L2,5)
    sl=np.s_[lo[1]:hi[1],lo[0]:hi[0]]
    keep=(depth>max(2.5,3*blur))&reliable(q6[sl],conf[sl])
    y,x=np.nonzero(keep)
    if len(y)<40:raise ValueError("sparse_roof")
    x+=lo[0]
    y+=lo[1]
    obs=q6[y,x].astype(float)/64.-dcx
    rays=np.column_stack(((x-cx)/fx,(y-cy)/fy,np.ones(len(x))))
    desk=rays@p
    roof=desk*b/(b-q[5])
    good=(desk>fx*B/12000)&(np.abs(obs-roof)<max(5*noise,.15))
    k=np.rint(roof+dcx).astype(int)
    good&=(x>6)&(x<w-7)&(y>4)&(y<h-5)&(x-k>6)&(x-k<w-7)
    if good.sum()<40 or good.mean()<.35:raise ValueError("unsupported_roof")
    if np.median(roof[good]-desk[good])<5*noise:raise ValueError("unseparated_roof")
    y,x,rays,obs,k,desk=[a[good] for a in (y,x,rays,obs,k,desk)]
    # Tile scores count spatially distinct observations instead of one vote per pixel.
    u=(x-x.min())*4//(1+np.ptp(x))
    v=(y-y.min())*4//(1+np.ptp(y))
    groups=u+4*v
    ids=np.arange(len(y))
    if len(y)>1800:ids=(np.arange(1800)*(len(y)/1800.)).astype(int)
    return [a[ids] for a in (y,x,rays,obs,k,desk,groups)]


def score(tiles,rays,k,cam,p,dy,d0,scale):
    a,c,jl,jr=stereo(tiles,rays,k,cam,np.r_[p*scale,dy])
    if min(np.std(a),np.std(c))<3.:raise ValueError("no_roof_texture")
    # Fit relative response and offset as nuisance terms in the two-eye Jacobian.
    gain=np.clip(np.std(a)/np.std(c),.65,1.55)
    residual=a-gain*c
    residual-=np.median(residual)
    sigma=max(.8,float(mad(residual)))
    weight=1./(1.+(residual/(2.5*sigma))**2)
    grad=(jl[:,:3]-gain*jr[:,:3])@(p/d0)
    ind=np.column_stack((grad,np.ones(len(c)),c-c.mean()))
    info=ind.T@(weight[:,None]*ind)
    if np.linalg.cond(info)>1.e6:raise ValueError("weak_roof_gradient")
    inv=np.linalg.inv(info)
    proj=ind@inv[:,0]
    total=float(proj@(weight*residual))
    influence=proj*weight*residual
    # Residual photon and quantization noise, before accounting for correlated patches.
    formal=sigma*np.sqrt(inv[0,0])
    return -total,formal,influence,proj**2*weight,float(np.corrcoef(a,c)[0,1])


def estimate(images,q6,conf,q,scene,noise,desk,blur=.85):
    n,b,basis,cam=scene
    if not (.4<blur<1.7 and np.isfinite(noise) and noise>0
            and 3<q[5]<b-3 and abs(desk["shift_y_px"])<.5):raise ValueError("invalid_support")
    p=-n*(cam[0]*cam[4]/b)
    y,x,rays,obs,k,ref,groups=sites(q6,conf,q,scene,noise,blur)
    d0=float(np.median(ref))
    tiles=patch(images[0],y,x),patch(images[1],y,x-k)
    dy=desk["shift_y_px"]
    base=b/(b-q[5])
    delta=0.
    for i in range(9):
        scale=base+delta/d0
        move,formal,influence,energy,corr=score(tiles,rays,k,cam,p,dy,d0,scale)
        if abs(move)<.0002:break
        delta+=move
        if abs(delta)>max(.15,5*noise):raise ValueError("roof_outside_observation")
    else:raise ValueError("roof_motion")
    if corr<.75 or not np.isfinite(corr):raise ValueError("no_roof_correlation")
    energy=np.bincount(groups,weights=energy,minlength=16)
    bins=np.bincount(groups,weights=influence,minlength=16)
    fraction=energy/energy.sum()
    effective=1./np.sum(fraction**2)
    if effective<3 or fraction.max()>.55:raise ValueError("local_patch_only")
    blocks=float(np.sqrt(np.sum((bins/(1.-fraction))**2)))
    sigma=float(max(blocks,formal))
    height=b*(1.-1./scale)
    if not 3<height<b-3:raise ValueError("invalid_roof")
    # Height difference b - b/scale. Conditional on local measured normal.
    # Propagate both plane errors. Plane tilt is checked independently later.
    std=b/d0*np.hypot(desk["sigma_px"],sigma/scale**2)
    if not np.isfinite([height,std,corr,formal,delta]).all() or std<=0:raise ValueError("bad_roof_statistics")
    fit=abs(obs-ref*scale)
    alternative=abs(obs-ref)
    if (np.mean(fit<max(.08,4.*noise))<.60 or
            np.median(alternative-fit)<3.*noise):raise ValueError("no_depth_preference")
    return dict(height_mm=float(height),sigma_mm=float(std),samples=len(x),blocks=float(effective),
                correction_px=float(delta),disparity_px=d0*scale,vertical_px=dy,
                correlation=corr,sigma_px=sigma,measured_residual_px=float(np.median(fit)),
                better_than_flat_px=float(np.median(alternative-fit)),iterations=i+1)

