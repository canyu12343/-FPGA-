"""Select native Q6 samples consistent with two observed panel outlines.

This deliberately cannot emit dimensions or a synthetic point. A candidate
cuboid defines a visibility test only. Keep each original measurement on
its original ray. Do not let an occluded right surface endorse a left one.
"""
from workstation_depth_v9 import np
from contest_mesh_v9 import basis,_select_samples
from raw_surface_v9 import require,DT,NMIN
from panel_policy_v9 import pose,common_region,edge_margin
from surface_compete_v9 import valid_proof
from udp_contest_v9 import reliable


def panel_hypothesis(fit,cam,loc,shape):
    require(loc["found"] and valid_proof(loc),"missing_position")
    require("parallax" in fit and "overlap" in fit and "edge_significance" in fit,"no_common_edges")
    # This does not waive metrology checks. Neither the model nor its sizes
    # are handed to the viewer, exported, or used in a published measurement.
    require(.7<=fit["desk"]["support"]<=1. and abs(fit["desk"]["shift_y_px"])<.5,"unregistered_support")
    require(np.isfinite(fit["edge_significance"]) and fit["edge_significance"]>=3.,"weak_crease")
    require(len(fit["fit"]["gains"])==2 and min(fit["fit"]["gains"])>0.,"weak_silhouette")
    edge_margin(fit["parallax"])
    dims,model=pose(fit,cam)
    area=common_region(loc,model,shape)
    require(abs(area-fit["overlap"])<1.e-6,"changed_overlap")
    return dict(model,dimensions_mm=dims)


def hits(u,v,cam,geometry,eye):
    corners,axes,sizes=geometry
    u=np.asarray(u,dtype=float)
    v=np.asarray(v,dtype=float)
    start=(np.array([eye*cam["baseline_mm"],0.,0.])-corners[0])@axes.T
    rays=np.column_stack(((u-cam["cx"]+eye*cam["d_cx"])/cam["fx"],
                          (v-cam["cy"])/cam["fy"],np.ones(len(u))))@axes.T
    parallel=abs(rays)<1.e-12
    denominator=np.where(parallel,1.,rays)
    a=-start/denominator
    b=(sizes-start)/denominator
    front=np.where(parallel,-np.inf,np.minimum(a,b))
    back=np.where(parallel,np.inf,np.maximum(a,b))
    k=front.argmax(axis=1)
    near=front.max(axis=1)
    ok=(near>0.)&(near<=back.min(axis=1))&~(parallel&((start<0.)|(start>sizes))).any(axis=1)
    side=k*2+(rays[np.arange(len(u)),k]<0)
    px=np.divide(cam["fx"]*cam["baseline_mm"],near,out=np.zeros(len(u)),where=ok)
    return ok,side,px


def choose(q,c,left,model,cam):
    v,_,info=_select_samples(q,c,left,model,cam)
    require(len(v)>=NMIN,"too_few_visible_points")
    geometry=basis(model)
    y,x=v["v"],v["u"]
    d=q[y,x].astype(float)/64.-cam["d_cx"]
    r=x.astype(float)-v["q"].astype(float)/64.
    first,side,front=hits(x.astype(float),y,cam,geometry,0)
    second,other,back=hits(r,y,cam,geometry,1)
    require(first.all() and np.array_equal(side,v["side"]),"disagreeing_left_camera")
    require(reliable(q[y,x],c[y,x]).all() and np.array_equal(v["q"],q[y,x]),"unsupported_points")
    # Both sides must be the frontmost intersection along the two measured rays.
    same=second&(r>=0)&(r<=q.shape[1]-1)&(side==other)
    error=np.maximum(abs(d-front),abs(d-back))
    obs=np.empty(len(v),DT)
    for name in DT.names:obs[name]=v[name]
    # Reproject the OBSERVED code at full host precision, not the ray-box hit.
    z=cam["fx"]*cam["baseline_mm"]/d
    obs["xyz"]=np.column_stack(((x.astype(float)-cam["cx"])*z/cam["fx"],
                                (y.astype(float)-cam["cy"])*z/cam["fy"],z))
    keep=same&(error<=3.5*info["desk_sigma_px"])
    strict=keep&(error<=.125)
    return obs,keep,strict


def sample(images,cam,loc,fit):
    l,r,q,c=images
    model=panel_hypothesis(fit,cam,loc,q.shape)
    return choose(q,c,l,model,cam)


def foreground(images,cam,loc):
    from optical_meter_v9 import measure
    l,r,q,c=images
    fit=measure((l,r),q,c,cam,loc)
    v,keep,_=sample(images,cam,loc,fit)
    require(int(keep.sum())>=NMIN,"too_few_shared_points")
    a=v[keep]
    a.setflags(write=False)
    return a
