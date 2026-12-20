"""Rigidity-constrained alignment on a cuboid's top and a local desk annulus.
This fits two plane offsets. It never replaces or searches the disparity map.
"""
import numpy as np
import cv2
from silhouette_v71 import project
from plane_model_v7 import mad


def _shift(eye,y,x,s):
    # Symmetric Blackman-windowed sinc warp. OpenCV's default 1/32-pixel
    # interpolation table is too coarse for a shared height correction.
    offsets=np.arange(-8,9)
    value=eye[y[:,None],x[:,None]+offsets].astype(float)
    u=s[:,None]-offsets
    angle=u*(np.pi/8.)
    sinc=np.sinc(u)
    cosine=np.cos(angle)
    window=.42+.5*cosine+.08*np.cos(2*angle)
    kernel=sinc*window
    kernel[abs(u)>=8.]=0.
    norm=kernel.sum(axis=1)
    profile=(kernel*value).sum(axis=1)/norm
    # Differentiate the actual normalized kernel. Central differences
    # underestimate the gradient of dense stripes, causing large Newton steps.
    ds=np.divide(np.cos(np.pi*u)-sinc,u,out=np.zeros_like(u),where=np.abs(u)>1.e-8)
    dw=-(np.pi/8.)*(.5*np.sin(angle)+.16*np.sin(2*angle))
    dk=ds*window+sinc*dw
    dk[abs(u)>=8.]=0.
    grad=(dk*(value-profile[:,None])).sum(axis=1)/norm
    return profile,grad


def _offset(images,y,x,desk,scale,dcx,sd,slope):
    left,right=images
    if len(y)<80:raise ValueError("insufficient_samples")
    # Evenly spaced rows of the support, deterministic subsampling.
    idx=np.linspace(0,len(y)-1,min(1800,len(y)),dtype=int)
    y,x=y[idx],x[idx]
    ref=desk[y,x]
    center=np.median(ref)
    if center<=1:raise ValueError("near_horizon")
    base=ref*scale+dcx
    shape=ref/center
    integer=np.rint(base).astype(int)
    xr=x-integer
    good=(x>=8)&(xr>=8)&(x<left.shape[1]-8)&(xr<left.shape[1]-8)
    y,x,xr,base,integer,shape=[a[good] for a in (y,x,xr,base,integer,shape)]
    if len(y)<80:raise ValueError("insufficient_overlap")
    # Solve around the measured plane. The scalar offset is bounded by
    # measured disparity uncertainty. No new per-pixel depth is inferred.
    shift=0.
    bound=max(.05,3*sd)
    for iteration in range(6):
        slope_now=slope*(scale+shift/center)
        half=(base-integer+shift*shape)/(2.-slope_now)
        L,gL=_shift(left,y,x,half)
        R,gR=_shift(right,y,xr,-half)
        gain=np.clip(np.std(L)/max(1.,np.std(R)),.70,1.40)
        residual=L-gain*R
        residual-=np.median(residual)
        grad=(gL+gain*gR)*shape/(2.-slope_now)
        sigma=max(.6,float(mad(residual)))
        w=1/(1+(residual/(2.5*sigma))**2)
        slope_energy=w*grad**2
        energy=slope_energy.sum()
        error=w*grad*residual
        if energy/len(x)<4:raise ValueError("weak_texture")
        update=-error.sum()/energy
        if abs(shift+update)>bound:raise ValueError("beyond_depth_uncertainty")
        shift+=update
        if abs(update)<.0002:break
    if abs(update)>.004:raise ValueError("did_not_converge")
    # Check spatial consistency rather than accepting a single high-contrast logo.
    patches=[]
    for high_y in (False,True):
        for high_x in (False,True):
            group=((y>=np.median(y))==high_y)&((x>=np.median(x))==high_x)
            den=slope_energy[group].sum()
            if den>energy*.06:patches.append(float(-error[group].sum()/den))
    if len(patches)<3:raise ValueError("unbalanced_gradients")
    spread=np.std(patches)
    corr=np.corrcoef(L,R)[0,1]
    if not np.isfinite(corr) or corr<.75 or spread>max(.02,sd):
        raise ValueError("inconsistent_patches")
    return scale+shift/center,dict(delta=float(shift),center=float(center),spread=float(spread),
                  std_px=float(max(spread/np.sqrt(len(patches)),sigma/np.sqrt(energy))),
                  samples=len(x),corr=float(corr),noise=float(sigma))


def adjust(images,q,plane,basis,cam,sd,disp,valid):
    """Project predicted visible surfaces and fit the same scalar in both eyes."""
    n,b=plane["n"],plane["d"]
    uv=project(q,n,b,basis,cam,0)
    x0,y0=np.floor(uv.min(axis=0)).astype(int)-56
    x1,y1=np.ceil(uv.max(axis=0)).astype(int)+57
    h,w=disp.shape
    x0,y0=max(0,x0),max(0,y0)
    x1,y1=min(x1,w),min(y1,h)
    if min(y1-y0,x1-x0)<12:raise ValueError("no_roi")
    sl=np.s_[y0:y1,x0:x1]
    labels=np.zeros((y1-y0,x1-x0),np.uint8)
    def fill(points,color):
        cv2.fillConvexPoly(labels,cv2.convexHull(np.rint((points-[x0,y0])*16).astype("i")),color,shift=4)
    fill(uv,1)
    fill(uv[1::2],2)
    inside=cv2.distanceTransform((labels==2).astype("uint8"),cv2.DIST_L2,5)
    outside=cv2.distanceTransform((labels==0).astype("uint8"),cv2.DIST_L2,5)
    desk=plane["desk"]
    slope=plane["p"][0]/cam[0]
    def fit(mask,scale):
        agrees=abs(disp[sl]-scale*desk[sl])<max(.15,5*sd)
        y,x=np.nonzero(mask&agrees&valid[sl])
        return _offset(images,y+y0,x+x0,desk,scale,cam[-1],sd,slope)
    top,ta=fit(inside>min(4.,max(2.,.50*inside.max())),b/(b-q[5]))
    floor,fa=fit((outside>9.)&(outside<48.),1.)
    height=b/floor-b/top
    unc=b*np.hypot(ta["std_px"]/ta["center"],fa["std_px"]/fa["center"])
    if not np.isfinite([height,unc]).all() or not (3<height<b):raise ValueError("unobservable_height")
    return float(height),float(unc),dict(height=float(height),sigma_mm=float(unc),top=ta,floor=fa)

