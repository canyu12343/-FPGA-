"""Support core, multi-instance segmentation and visible box surfaces. Units mm."""
import cv2
import numpy as np
import plane_model_v7 as pm
from silhouette_v71 import fit_visible_hull, rot, project
from cuboid_solver_v7 import fit_cuboid_robust


def select_support_plane(rays,disp,valid,weights,fb,prior=None):
    base=pm.select_support_plane(rays,disp,valid,weights,fb,prior)
    p=base["p"]
    # Discard the contact band and plane intersections for local noise estimation.
    # Exclude missing returns from all local statistics. Never estimate from the
    # sign of the whole scene residual.
    def support(p):
        ref=rays@p
        return valid&(ref>.25)&(abs(disp-ref)<np.clip(.007*ref,.10,.35))
    clean=cv2.erode(support(p).astype("uint8"),np.ones((5,5),np.uint8)).astype(bool)
    y,x=np.nonzero(clean)
    if len(y)<300:return base
    if prior is None:
        # Orthogonal distances in mm: a disparity-space fit overweights the
        # near edge. Keep only one connected residual band around the first fit.
        y,x=np.nonzero(support(p))
        step=max(1,len(y)//32000)
        ids=y[::step],x[::step]
        pts=rays[ids].astype(float)*(fb/disp[ids])[:,None]
        n,b=base["n"],base["d"]
        for _ in range(3):
            residual=pts@n+b
            radius=max(1.,4.5*pm.mad(residual))
            wt=weights[ids]*(np.abs(residual)<radius)
            if wt.sum()<100:break
            center=np.average(pts,axis=0,weights=wt)
            A=pts-center
            _,vec=np.linalg.eigh((A.T*wt)@A)
            n=vec[:,0]
            if n@center>0:n=-n
            b=-n@center
        candidate=-fb*n/max(1,b)
        if np.linalg.norm(candidate-p)<.01*np.linalg.norm(p):
            p=candidate
    desk=rays@p
    mask=support(p)
    core=clean&mask
    if core.sum()<100:return base
    sigma,noise=pm.estimate_local_noise(disp-desk,core,max(12,disp.shape[1]//16))
    mag=np.linalg.norm(p)
    return dict(p=p,n=-p/mag,d=fb/mag,desk=desk,sigma=sigma,noise=noise,mask=mask)


def foreground_mask(model,disp,valid,left):
    diff=disp-model["desk"]
    height=model["d"]*diff/np.maximum(disp,.25)
    fg=valid&(model["desk"]>.25)&(diff>3.5*model["sigma"])&(height>6)&(height<.98*model["d"])
    # Reject isolated depth speckle without white/black reflectance thresholds.
    count,labels,stats,_=cv2.connectedComponentsWithStats(fg.astype("uint8"),8)
    keep=stats[:,4]>=30
    keep[0]=False
    return keep[labels]


def classify_surface_points(model,disp,valid,left):
    fg=foreground_mask(model,disp,valid,left)
    h,w=fg.shape
    joined=cv2.morphologyEx(fg.astype("uint8"),cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
    _,labels,stats,_=cv2.connectedComponentsWithStats(joined,8)
    options=[]
    for i,(x,y,s,t,area) in enumerate(stats[1:],1):
        if x<=1 or y<=1 or x+s>=w-1 or y+t>=h-1:continue
        options.append((area,i))
    if not options:raise ValueError("no_isolated_box")
    target=(labels==max(options)[1])&fg
    heights=model["d"]*(disp-model["desk"])/np.maximum(disp,.25)
    return np.where(valid,heights,0.),target


def surface_solution(left,right,cam,rays,disp,valid,weights,prior,refine):
    fx,fy,cx,cy,B,dcx=cam
    fb=fx*B
    plane=select_support_plane(rays,disp,valid,weights,fb,prior)
    n,b=plane["n"],plane["d"]
    hmap,mask=classify_surface_points(plane,disp,valid,left)
    h,w=mask.shape
    # Views must actually contain the silhouette. Rectification can move the
    # nominal boundary inwards relative to the edge of the pixel array.
    y,x=np.nonzero(mask)
    if len(x)<80:raise ValueError("sparse_surface")
    if min(x.min(),y.min(),w-1-x.max(),h-1-y.max())<=5:raise ValueError("clipped_surface")
    ex=np.cross(n,[1.,0.,0.])
    ex/=np.linalg.norm(ex)
    basis=np.column_stack((ex,np.cross(n,ex)))
    rad=cv2.distanceTransform(mask.astype("uint8"),cv2.DIST_L2,5)
    core=mask&(rad>min(5.,.3*rad.max()))
    # Use a density mode over interior heights. Side-wall samples populate
    # a broad interval. Only a parallel surface should form a sharp peak.
    if core.sum()<40:raise ValueError("thin_surface")
    levels=hmap[core]
    noise=plane["noise"]*b/np.median(disp[core])
    reach=np.percentile(levels,99)
    step=max(.5,noise,.005*reach)
    hist,bins=np.histogram(levels,bins=np.arange(0,max(4*step,reach+3*step),step))
    smooth=np.convolve(hist,[1,2,3,2,1],"same")[:len(hist)]
    smooth[bins[:-1]<.55*reach]=0
    peak=(np.argmax(smooth)+.5)*step
    near=core&(abs(hmap-peak)<3*step)
    if near.sum()<32:raise ValueError("ambiguous_height")
    H=float(np.median(hmap[near]))
    if H<max(6,5*noise) or H>=b:raise ValueError("height_unresolved")
    useful=mask&(hmap>.12*H)&(hmap<H+max(.09*H,4*step))
    pts=(rays[useful]*(fb/disp[useful,None]))@basis
    if len(pts)<3 or not np.isfinite(pts).all():
        raise ValueError("empty_footprint")
    heights=hmap[useful]
    side=pts[(heights>.2*H)&(heights<.8*H)]
    # Minimum trimmed area on the support plane. Includes visible side walls
    # at their actual depth, never projected onto a fictitious top plane.
    sub=pts[::max(1,len(pts)//3000)]
    grid=np.deg2rad(np.arange(0,90,.5))
    uv=sub@np.stack((np.cos(grid),np.sin(grid)))
    vu=sub@np.stack((-np.sin(grid),np.cos(grid)))
    area=np.prod([np.ptp(np.percentile(c,[.5,99.5],axis=0),axis=0) for c in (uv,vu)],axis=0)
    theta=grid[np.argmin(area)]
    lo,hi=np.percentile(pts@rot(theta),[.5,99.5],axis=0)
    q0=np.r_[((lo+hi)*.5)@rot(theta).T,theta,(hi-lo)/.99,H]
    if min(q0[3:5])*fx/np.median(fb/disp[mask])<10:raise ValueError("unresolved_width")
    if not refine:raise ValueError("requires_two_views")
    route="two_view_surface"
    try:
        q,info=fit_visible_hull((left,right),q0,basis,n,b,cam,side)
        if not info["accepted"]:raise ValueError("uncertain_hull")
    except ValueError:
        # Rounded corners can defeat full line matching. Verify on independent
        # samples along the middle of the four edges and check depth support.
        q,info=fit_cuboid_robust([a.astype("f") for a in (left,right)],q0,basis,n,b,cam,hmap[near])
        if not info["accepted"] or info["edges"]<6 or info["after"]>.7:
            raise ValueError("unconfirmed_edges")
        route="depth_and_edges"
    # Test the untrimmed support footprint as well as the interior height.
    # A crushed parcel or a sliver of wall must not be labelled a cuboid.
    coords=(pts-q[:2])@rot(q[2])
    projected=2*np.abs(coords)/q[3:5]
    if np.mean(np.max(projected,axis=1)>1.12)>.08 or near.sum()<.08*core.sum():
        raise ValueError("non_cuboid")
    for i in (0,1):
        uv=project(q,n,b,basis,cam,i)
        if np.any((uv<1)|(uv>=[w-1,h-1])):raise ValueError("clipped_hull")
    L,W=sorted(q[3:5],reverse=True)
    V=L*W*q[5]
    return dict(valid=True,L_mm=L,W_mm=W,H_mm=q[5],volume_mm3=V,volume_cm3=V/1000,
                plane_n=n.tolist(),plane_d=float(b),sigma_H_mm=float(pm.mad(hmap[near])),
                desk_noise_px=plane["noise"],top_points=int(near.sum()),fit=info,
                center_table_mm=q[:2].tolist(),yaw_rad=q[2],dims_xy_mm=q[3:5].tolist(),
                route=route)

