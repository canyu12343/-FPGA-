"""Offline comparison of raw Q6 surface centroids under nonuniform sampling.

A supported stereo contour may propose a surface. No synthetic coordinate
contributes to the returned centre. The pose sets strata and quadrature
weights only. Do not interpret the result as a volume centre or grasp pose.
"""
from workstation_depth_v9 import np,cv2
from raw_surface_v9 import require
from surface_compete_v9 import valid_proof
from surface_select_v9 import contours
from tangent_cuboid_v9 import dimensions,base
from desk_registration_v9 import register
from silhouette_v71 import rot
from udp_contest_v9 import reliable
from contest_geometry_v9 import camera_ok
FAIL=(ValueError,np.linalg.LinAlgError,cv2.error,FloatingPointError)
NAMES=("clipped","cells","balanced")


def iou(box,polygon):
    a=np.asarray(box,dtype=int)
    b=np.r_[np.floor(polygon.min(0)),np.ceil(polygon.max(0))]
    lo=np.maximum(a[:2],b[:2])
    hi=np.minimum(a[2:],b[2:])
    area=lambda x:np.prod(x[2:]+1-x[:2])
    common=np.prod(np.maximum(hi-lo+1,0))
    return float(common/(area(a)+area(b)-common))


def propose(pair,q,c,cal,loc):
    camera_ok(cal)
    require(loc.get("found") and valid_proof(loc),"no_position")
    require(q.ndim==2 and len(pair)==2 and pair[0].shape==pair[1].shape==c.shape==q.shape
            and q.dtype=="<u2" and c.dtype==pair[0].dtype==pair[1].dtype=="u1","incorrect_format")
    scene,noise=base(q,c,cal,(loc["n"],loc["plane_d"],loc["sigma"]))
    p=np.asarray(loc["plane_disp"])
    edges=contours(pair,q,c,cal,p,noise)
    area=iou(loc["box"],edges[0]["path"])
    require(area>=.5,"different_region")
    start,info=dimensions(edges,scene)
    require(info["rms_px"]<2.5,"weak_boundaries")
    return scene,edges,start,dict(rms=info["rms_px"],overlap=area)


def align(pair,q,c,loc,scene,edges,start,stats):
    fresh,desk=register(pair,q,c,scene,start,loc["sigma"])
    require(desk["support"]>=.7 and abs(desk["shift_y_px"])<.5,"poor_desk")
    pose,info=dimensions(edges,fresh,desk["shift_y_px"])
    require(info["rms_px"]<2.5,"weak_aligned_boundary")
    return fresh,pose,dict(stats,desk=desk["support"],vertical=desk["shift_y_px"],
                           rms=info["rms_px"],noise=desk["sigma_px"])


def visible(scene,pose,x,y,eye):
    n,b,basis,cam=scene
    fx,fy,cx,cy,B,dc=cam
    R=np.column_stack((basis@rot(pose[2]),n))
    origin=(np.array([eye*B,0.,0.])-basis@pose[:2]-(pose[5]*.5-b)*n)@R
    rays=np.column_stack(((x-cx+eye*dc)/fx,(y-cy)/fy,np.ones(len(x))))
    dirs=rays@R
    parallel=abs(dirs)<1.e-12
    divisor=np.where(parallel,1.,dirs)
    t0=(-origin-pose[3:]*.5)/divisor
    t1=(-origin+pose[3:]*.5)/divisor
    near=np.where(parallel,-np.inf,np.minimum(t0,t1))
    high=np.min(np.where(parallel,np.inf,np.maximum(t0,t1)),axis=1)
    low=near.max(1)
    idx=near.argmax(1)
    face=idx*2+(dirs[np.arange(len(x)),idx]<0)
    valid=(low>135.)&(low<4500.)&(low<=high)&~(parallel&(abs(origin)>pose[3:]*.5)).any(1)
    return valid,low,face


def weights(residual,groups,all_bins,profile):
    """Post-stratify and balance first moments with nonnegative bounded weights."""
    present=np.bincount(groups,minlength=len(all_bins))
    require(np.count_nonzero(present)>=8,"samples_too_concentrated")
    mass=all_bins[present>0].sum()/all_bins.sum()
    w=1./(1.+residual**2)
    # Never give one measurement unlimited influence over missing areas.
    w*=np.minimum(4.,all_bins[groups]/present[groups])
    w/=w.sum()
    initial=w.copy()
    want=profile.mean(0)
    spread=np.maximum(profile.std(0),1.e-6)
    x=(profile-want)/spread
    # The caller stores the sampled values in the first len(w) entries.
    a=x[:len(w)]
    for _ in range(5):
        gradient=w@a
        if np.linalg.norm(gradient)<1.e-4:break
        delta=a-gradient
        cov=(delta.T*w)@delta
        step=np.linalg.solve(cov+.05*np.eye(a.shape[1]),gradient)
        candidate=w*np.exp(np.clip(-a@step,-1.,1.))
        w=np.clip(candidate/candidate.sum(),initial/4.,4.*initial)
        w/=w.sum()
    return initial,w,float(mass)


def estimate(q,c,loc,edges,scene,pose,noise):
    n,b,_,cam=scene
    fx,fy,cx,cy,B,dc=cam
    left=edges[0]["path"]
    x0,y0=np.floor(left.min(0)).astype(int)
    x1,y1=np.ceil(left.max(0)).astype(int)
    width,height=x1-x0+1,y1-y0+1
    require(x0>=0 and y0>=0 and y1<q.shape[0] and x1<q.shape[1] and
            8<=min(width,height) and width*height<=q.size//2,"unbounded_window")
    yy,xx=np.mgrid[y0:y1+1,x0:x1+1]
    hit,z,side=visible(scene,pose,xx.ravel(),yy.ravel(),0)
    require(hit.sum()>=64,"too_few_intersections")
    y,x=yy.ravel()[hit],xx.ravel()[hit]
    z,side=z[hit],side[hit]
    d=q[y,x].astype(float)/64.-dc
    floor=-(n[0]*(x-cx)/fx+n[1]*(y-cy)/fy+n[2])*(fx*B/b)
    expect=fx*B/z
    # Keep the established Q6 floor separation, adding independent face and eye constraints.
    sigma=max(1./64.,min(loc["sigma"],noise))
    width_px=np.maximum(4.*sigma,.02*expect)
    valid=(reliable(q[y,x],c[y,x])&(d>fx*B/4500.)&(d<fx*B/135.)&
           (d-floor>2.5*sigma)&(abs(d-expect)<=width_px))
    ids=np.flatnonzero(valid)
    require(len(ids)>=40,"sparse_left_support")
    right=x[ids]-d[ids]-dc
    ok,rng,other=visible(scene,pose,right,y[ids],1)
    same=ok&(right>=0.)&(right<q.shape[1])&(side[ids]==other)
    same&=abs(d[ids]-fx*B/np.maximum(rng,135.))<=width_px[ids]
    picked=ids[same]
    require(len(picked)>=40 and len(picked)>=.08*len(x),"sparse_same_face")
    rest=np.ones(len(x),bool)
    rest[picked]=False
    # Subdivide by visible face and image cell. Aperture and pitch set no size prior.
    bins=side*36+(y-y0)*6//height*6+(x-x0)*6//width
    all_bins=np.bincount(bins,minlength=216)
    residual=(d[picked]-expect[picked])/(.5*width_px[picked])
    profile=np.column_stack((x,y,z))
    cells,balanced,mass=weights(residual,bins[picked],all_bins,
                                np.concatenate((profile[picked],profile[rest])))
    xx,yy,zz=x[picked],y[picked],fx*B/d[picked]
    points=np.column_stack(((xx-cx)/fx*zz,(yy-cy)/fy*zz,zz))
    result={}
    for key,w in zip(NAMES,(np.full(len(picked),1./len(picked)),cells,balanced)):
        require((w>0.).all() and abs(w.sum()-1.)<1.e-7,"invalid_weights")
        eff=1./(w@w)
        X,Y,Z=(w@points).tolist()
        u,v=fx*X/Z+cx,fy*Y/Z+cy
        a,t,A,T=loc["box"]
        require(min(eff,len(picked))>=16 and a-.5<=u<=A+.5 and t-.5<=v<=T+.5,"unreliable_mass")
        result[key]=dict(xyz_mm=[X,Y,Z],u=u,v=v,effective=float(eff),maximum_weight=float(w.max()))
    return dict(results=result,pixels=len(x),matched=len(picked),sampled_area=mass,
                median_residual_px=float(np.median(d[picked]-expect[picked])))

