"""Height-free initialization of a rectangular extrusion on a measured plane.

A projected point lifted to the table is a homothety about the optical
centre projected onto that plane. If h=H/b, the apparent footprint is the
convex hull of a rectangle F and F/(1-h). Its support in any direction is
max(S_F, S_F/(1-h)). This holds for an off-axis perspective camera.
This module supplies a seed only, not a depth estimate for each pixel.
"""
import numpy as np
import cv2
from scipy.optimize import least_squares
from silhouette_v71 import project,rot
from plane_model_v7 import mad


def boundary(region):
    x,y,w,h=cv2.boundingRect(region.astype('uint8'))
    if min(x,y,region.shape[1]-x-w,region.shape[0]-y-h)<3 or min(w,h)<5:raise ValueError("partial_mask")
    crop=region[y-1:y+h+1,x-1:x+w+1].astype("uint8")
    contours,_=cv2.findContours(crop,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
    mask=np.zeros_like(crop)
    cv2.drawContours(mask,[max(contours,key=cv2.contourArea)],-1,1,-1)
    r,c=np.nonzero(mask[:-1]!=mask[1:])
    k,j=np.nonzero(mask[:,:-1]!=mask[:,1:])
    points=np.vstack([np.c_[c,r+.5],np.c_[j+.5,k]])+[x-1,y-1]
    if len(points)<22:raise ValueError("short_contour")
    return points


def rays_for_points(points,cam):
    fx,fy,cx,cy=cam[:4]
    return np.column_stack(((points[:,0]-cx)/fx,(points[:,1]-cy)/fy,np.ones(len(points))))


def hypotheses(uv,n,b,basis,cam):
    ray=rays_for_points(uv,cam)
    den=-(ray@n)
    if den.min()<=.01:raise ValueError("projection_on_horizon")
    p=(ray@basis)*(b/den[:,None])
    a=np.arange(0.,np.pi*.5,np.pi/180.)
    c,s=np.cos(a),np.sin(a)
    u=np.stack([c,s],axis=1)
    v=np.stack([-s,c],axis=1)
    axes=np.stack([u,v],axis=-1) # (theta, global, local)
    short=p[::max(1,len(p)//350)]
    dots=np.einsum("ij,ajk->aik",short,axes)
    low,high=np.percentile(dots,[.75,99.25],axis=1)
    delta=np.maximum(high,0.)-np.minimum(low,0.)
    hmax=np.min((high-low)/np.maximum(delta,.1),axis=1)
    k=np.linspace(.025,.975,25)[None,:]*np.minimum(.92,hmax)[:,None]
    lo=low[:,None,:]-np.minimum(low,0.)[:,None,:]*k[:,:,None]
    hi=high[:,None,:]-np.maximum(high,0.)[:,None,:]*k[:,:,None]
    size=hi-lo
    center=np.einsum("ahk,ajk->ahj",(hi+lo)*.5,axes)
    # A directional support fit rejects superfluous area. All candidate
    # rectangles use the same observed contour, without measured dimensions.
    theta=np.arange(64)*np.pi/32.
    dirs=np.stack([np.cos(theta),np.sin(theta)])
    target=np.percentile(short@dirs,99.25,axis=0)
    ab=np.abs(np.einsum("ajk,jf->akf",axes,dirs))
    body=center@dirs+.5*(size@ab)
    estimate=np.maximum(body,body/(1.-k[:,:,None]))
    spread=np.maximum(.5*(target+np.roll(target,32)),1.)
    score=np.mean(abs(estimate-target)/spread,axis=2)
    score[(size.min(axis=2)<3.1)|(k*b<3.1)]=np.inf
    attempted=[]
    for i in np.argsort(score.ravel()):
        ai,ki=np.unravel_index(i,score.shape)
        if not np.isfinite(score[ai,ki]):break
        q=np.r_[center[ai,ki],a[ai],size[ai,ki],b*k[ai,ki]]
        if any(abs(np.sin(2*(prev[2]-q[2])))<.12 and abs(q[5]-prev[5])<.18*q[5] for prev in attempted):
            continue
        attempted.append(q)
        if len(attempted)>=4:break
    if not attempted:raise ValueError("no_perspective_seed")
    return attempted


def margin(pts,uv):
    ph=cv2.convexHull(uv.astype("f"),returnPoints=False).ravel()
    p=uv[ph]
    tangent=np.roll(p,-1,axis=0)-p
    normal=np.stack((-tangent[:,1],tangent[:,0]),axis=1)/np.maximum(np.linalg.norm(tangent,axis=1,keepdims=True),1.e-6)
    return np.min(pts@normal.T-np.sum(normal*p,axis=1),axis=1)


def fit_boundary(region,n,b,basis,cam):
    points=boundary(region)
    pts=points[::max(1,len(points)//400)]
    possible=hypotheses(pts,n,b,basis,cam)
    angle=np.pi*np.arange(32)/16.
    u=np.stack([np.cos(angle),np.sin(angle)])
    upper=np.percentile(pts@u,99.5,axis=0)
    def error(q):
        uv=project(q,n,b,basis,cam,0)
        return np.r_[margin(pts,uv),.75*((uv@u).max(axis=0)-upper)]
    solutions=[]
    for seed in possible:
        try:
            sol=least_squares(error,seed,loss="soft_l1",f_scale=.7,x_scale="jac",max_nfev=44,
                     bounds=([-np.inf,-np.inf,-np.pi,3.,3.,3.],[np.inf,np.inf,np.pi,np.inf,np.inf,b-1.]))
            if not np.isfinite(sol.x).all() or sol.active_mask.any():continue
            solutions.append((sol.cost,sol.x))
        except ValueError:continue
    if not solutions:raise ValueError("ill_conditioned_outline")
    merit,q=min(solutions,key=lambda s:s[0])
    residual=abs(margin(pts,project(q,n,b,basis,cam,0)))
    if np.median(residual)>2.5:raise ValueError("non_cuboid_outline")
    return q,dict(attempts=len(possible),solved=len(solutions),points=len(points),
                  p50=float(np.median(residual)),p90=float(np.percentile(residual,90)))


def contrast(left,plane,d,valid,sd):
    """A connected plateau needs independent above-table disparity evidence."""
    h,w=left.shape
    img=cv2.GaussianBlur(left.astype("f"),(0,0),1.65)
    desk=img[plane["mask"]][::5]
    center=float(np.median(desk))
    noise=max(2.,mad(desk))
    evidence=valid&(d>plane["desk"]+2.*sd)&(plane["desk"]>.25)
    choices=[]
    for sign in (1,-1):
        field=sign*(img-center)
        initial=field>max(8.,noise*2.25)
        mask=cv2.morphologyEx(initial.astype("uint8"),cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
        mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(7,7)))
        count,lab,stats,_=cv2.connectedComponentsWithStats(mask,8)
        good=np.bincount(lab[evidence],minlength=count)
        for ix in np.flatnonzero((stats[1:,4]>=100)&(good[1:]>=20))+1:
            x,y,s,t,k=map(int,stats[ix])
            if min(x,y,w-x-s,h-y-t)<4 or min(s,t)<6 or k<.30*s*t or good[ix]<.025*k:continue
            sl=np.s_[y:y+t,x:x+s]
            sel=lab[sl]==ix
            gap=np.median(field[sl][sel])
            if gap<max(12.,2.45*noise):continue
            score=k*(k/(s*t))*min(1.,good[ix]/(.22*k))*min(8.,gap/noise)
            choices.append((score,sign,x,y,s,t,sel,gap))
    if not choices:raise ValueError("no_supported_plateau")
    _,sign,x,y,s,t,sel,gap=max(choices,key=lambda c:c[0])
    a,b,c,e=max(0,y-14),min(h,y+t+14),max(0,x-14),min(w,x+s+14)
    field=sign*(img[a:b,c:e]-center)
    half=cv2.morphologyEx((field>.50*gap).astype("uint8"),cv2.MORPH_CLOSE,np.ones((5,5),np.uint8))
    _,lab,stats,_=cv2.connectedComponentsWithStats(half,8)
    sizes=np.bincount(lab[y-a:y-a+t,x-c:x-c+s][sel])
    if len(sizes)<2:raise ValueError("empty_plateau")
    ix=1+np.argmax(sizes[1:])
    x0,y0,u,v,k=stats[ix]
    if k<.3*s*t or min(x0,y0,e-c-x0-u,b-a-y0-v)<1:raise ValueError("truncated_plateau")
    roi=np.zeros_like(valid)
    roi[a:b,c:e]=lab==ix
    return roi,dict(contrast=float(gap),background=float(center),noise=float(noise),polarity=sign)

