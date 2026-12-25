"""Inverse-depth solid constraints on a calibrated desk. No image features.

For each viewing ray, the nearest admissible point of a solid cuboid has
disparity min(entering plane disparities). The ray hits it if this value
exceeds max(exiting plane disparities). A positive foreground threshold
clips each near plane against the table plus that threshold. All of these
inequalities are affine in undistorted pixel coordinates.

Designed as a diagnostic upper bound for well sampled disparity, not a
replacement for the raw stereo matcher on an under-textured surface.
"""
import numpy as np
import cv2
from scipy.optimize import least_squares
from silhouette_v71 import rot
from metrology_v6 import canonicalize_pair
from observed_cuboid_v9 import support,initialize,camera_rays
from plane_model_v7 import mad


def planes(q,fb,n,b,basis):
    R=rot(q[2])
    c=q[:2]@R
    axes=basis@R
    if q[5]>=b:raise ValueError("eye_inside_height")
    enter=[-n*(fb/(b-q[5]))]
    leave=[-n*(fb/b)]
    for j,t in enumerate(c):
        for s in (-1,1):
            l=t+s*.5*q[j+3]
            if abs(l)<1e-8:
                # A face through the eye is an angular boundary. In the
                # zero limit it contributes only to the far constraints.
                l=s*1e-8
            face=axes[:,j]*(fb/l)
            if s*l>0:leave.append(face)
            else:enter.append(face)
    return np.stack(enter),np.stack(leave)


def projected_margin(enter,leave,cam,ray,step):
    # Signed minimum margin to the projected halfspaces, in pixel units.
    dif=enter[:,None,:]-leave[None,:,:]
    if np.ndim(step)==0:dif[:,0,2]-=step
    co=dif.reshape(-1,3)
    norm=np.linalg.norm(co[:,:2]/np.array(cam[:2]),axis=1)
    scaled=co/np.maximum(norm[:,None],1.e-9)
    d=ray@scaled.T
    if np.ndim(step):
        # Per-ray displacement of the acceptance boundary due to quantization.
        ix=np.arange(0,len(co),len(leave))
        d[:,ix]-=step[:,None]/np.maximum(norm[ix],1.e-9)
    return np.min(d,axis=1)


def region(d,valid,plane,sd):
    delta=d-plane["desk"]
    b=plane["d"]
    fg=valid&(delta>3.5*sd)&(plane["desk"]>.25)&(delta<.94*d)
    h,w=fg.shape
    blobs=cv2.morphologyEx(fg.astype("uint8"),cv2.MORPH_OPEN,cv2.getStructuringElement(cv2.MORPH_CROSS,(3,3)))
    blobs=cv2.morphologyEx(blobs,cv2.MORPH_CLOSE,np.ones((5,5),np.uint8))
    _,label,stats,_=cv2.connectedComponentsWithStats(blobs,8)
    options=[]
    for i,(x,y,s,t,k) in enumerate(stats[1:],1):
        if min(x,y,w-x-s,h-y-t)<4 or min(s,t)<5 or k<70 or k<.2*s*t:continue
        options.append((k,i))
    if not options:raise ValueError("no_isolated_solid")
    _,ix=max(options)
    core=(label==ix).astype("uint8")
    near=cv2.dilate(core,np.ones((5,5),np.uint8))!=0
    inside=near&fg
    # Remove strata well beyond the principal inverse-depth component.
    values=delta[inside]/d[inside]
    lo,hi=np.percentile(values,[25,75])
    inside&=(delta<d*(hi+max(5.*(hi-lo),hi)))
    if inside.sum()<60:raise ValueError("few_solid_samples")
    return inside,b*delta/np.maximum(.25,d)


def fit(mask,ray,d,valid,plane,cam,sd,basis,hmap,frac):
    n,b=plane["n"],plane["d"]
    fb=cam[0]*cam[4]
    obs=d[mask]
    r=ray[mask].astype(float)
    points=(r@basis)*(fb/obs[:,None])
    seed=initialize(points,hmap[mask],sd*b/np.median(obs))
    stride=max(1,len(r)//1500)
    r=r[::stride]
    obs=obs[::stride]
    box=mask.astype('uint8')
    rim=cv2.morphologyEx(box,cv2.MORPH_GRADIENT,np.ones((3,3),np.uint8)).astype(bool)
    border=rim&valid
    eray=ray[border].astype(float)
    sign=np.where(mask[border],1.,-1.)
    # The first accepted disparity code starts half a quantization bin
    # before its centre. The exact shift depends on the table ray and dcx.
    quantum=1./(1<<frac)
    desk=plane["desk"][border].astype(float)+cam[5]
    threshold=(np.floor((desk+sd*3.5)/quantum)+.5)*quantum-desk
    mm_px=np.sqrt(seed[0]**2+seed[1]**2+(b-seed[5]*.5)**2)/cam[0]
    scale=np.r_[mm_px,mm_px,mm_px/max(seed[3:]),mm_px,mm_px,mm_px]
    bounds=np.maximum(np.array([10.,10.,8.,16.,16.,10.]),np.r_[seed[3:5]*.25,0.,seed[3:]*.5]/scale)
    low=np.maximum(-bounds,(np.r_[-np.inf,-np.inf,-np.inf,3.,3.,3.]-seed)/scale)
    high=bounds.copy()
    high[5]=min(high[5],(b-2.-seed[5])/scale[5])
    if min(-low)<=0 or min(high)<=0:raise ValueError("invalid_seed")
    def values(x,detailed=False):
        q=seed+x*scale
        near,far=planes(q,fb,n,b,basis)
        de=np.min(r@near.T,axis=1)-obs
        margin=projected_margin(near,far,cam,eray,threshold if detailed else 3.5*sd)
        return de,margin*sign
    x=np.zeros(6)
    for px in (1.,.15,.035):
        def loss(u):
            dist,marg=values(u)
            # A point centre supplies a one-sided constraint, not a statement
            # that a contour is expected to run through that pixel centre.
            a=dist/(max(1.,px*4)*sd)
            footprint=np.minimum(0.,marg-.02)/px
            return np.r_[a,footprint,.25*u/bounds]
        sol=least_squares(loss,x,bounds=(low,high),loss="soft_l1",x_scale='jac',max_nfev=45)
        x=sol.x
    if not np.isfinite(x).all() or not sol.success or sol.active_mask.any():raise ValueError("solid_bounds")
    # The rounded boundary is discontinuous across adjacent rays. Resolve it
    # only locally, after convergence of the continuous solid. Far from the
    # quantizer floor it provides no useful extra information.
    final=False
    floor=quantum/np.sqrt(12)
    if sd<2*floor:
        def quantized(u):
            dist,marg=values(u,True)
            excess=np.sign(dist)*np.maximum(abs(dist)-.5*quantum,0.)
            return np.r_[dist/sd,3.*excess/sd,np.minimum(0.,marg-.005)/.035]
        bounds=(np.maximum(low,x-.45),np.minimum(high,x+.45))
        sub=least_squares(quantized,x,bounds=bounds,loss="soft_l1",x_scale="jac",
                          ftol=1.e-6,xtol=1.e-6,max_nfev=30)
        if sub.success and not sub.active_mask.any() and np.isfinite(sub.x).all():
            x=sub.x
            final=True
    q=seed+scale*x
    diff,margin=values(x,final)
    return q,dict(depth_p50_px=float(np.median(abs(diff))),depth_p95_px=float(np.percentile(abs(diff),95)),
                  depth_fraction=float(np.mean(abs(diff)<3*sd)),edge_fraction=float(np.mean(margin>-.05)),
                  edge_error_p95=float(np.percentile(np.maximum(0,-margin),95)),seed=seed.tolist(),
                  rim_samples=len(sign),samples=len(obs),quantized=final)


def diagnostic(disp_q,*,fx,fy,cx,cy,baseline_mm,d_cx=0.,frac=6,conf_u8=None,prior=None):
    cam=(fx,fy,cx,cy,baseline_mm,d_cx)
    if disp_q.ndim!=2 or disp_q.dtype!=np.uint16 or min(disp_q.shape)<480:raise ValueError("input")
    if not np.isfinite(cam).all() or min(fx,fy,baseline_mm)<=0 or frac not in (4,6):raise ValueError("calibration")
    fb=fx*baseline_mm
    disp,valid,_,weights=canonicalize_pair(disp_q,frac,d_cx,conf_u8,True)
    if conf_u8 is not None:valid&=(conf_u8&16)==0
    valid&=(disp>fb/12000)&(disp<fb/120)
    ray=camera_rays(disp.shape,*cam[:4])
    plane=support(ray,disp,valid,weights,fb,prior)
    n,b=plane["n"],plane["d"]
    ex=np.cross(n,[1.,0.,0.])
    ex/=np.linalg.norm(ex)
    basis=np.column_stack((ex,np.cross(n,ex)))
    sd=max(1./(np.sqrt(12)*2**frac),mad((disp-plane["desk"])[plane["mask"]]))
    mask,hmap=region(disp,valid,plane,sd)
    q,info=fit(mask,ray,disp,valid,plane,cam,sd,basis,hmap,frac)
    L,W=sorted(q[3:5],reverse=True)
    # Strictly diagnostic. Without empirical coverage this cannot publish.
    return dict(valid=True,pred=[float(L),float(W),float(q[5])],normal=n.tolist(),
                pose=dict(center_table_mm=q[:2].tolist(),yaw_rad=float(q[2]),dims_xy_mm=q[3:5].tolist(),
                          plane_d=float(b),desk_noise_px=float(sd)),fit=info,release=False)

