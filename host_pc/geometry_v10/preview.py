"""A bounded refinement of the V9 *visible surface* location.

No new detection, dimensions, depth map, fitted XYZ substitution or history.
A face estimate only determines the weights of the actual Q6 observations.
Run on the location worker, never on the frame receiver or GUI thread.
"""
from silhouette_seed_v10 import (need, np, check_planes, bounds, FAIL, box_iou,
                                 base, dimensions, pair_seed, scene_dict, project_jacobian)
from stereo_location_v10 import measured, valid_proof, distributed, camera_ok
from area_center_v9 import visible, weights
from udp_contest_v9 import reliable

VERSION="OSC9-Q6-preview-1"

def visible_sample(q,c,table,pose,sigma):
    fx,fy,cx,cy,B,dc=table[-1]
    fb=fx*B
    for e in (1,0):
        l,t,r,b=bounds(project_jacobian(pose,*table,e)[0])
        need(l>=2 and t>=2 and r<q.shape[1]-2 and b<q.shape[0]-2 and
             0<(b-t+1)*(r-l+1)<q.size//2,"unsupported_roi")
    y,x=np.mgrid[t:b+1,l:r+1]
    x=x.ravel()
    y=y.ravel()
    hit,z,side=visible(table,pose,x,y,0)
    x,y,z,side=x[hit],y[hit],z[hit],side[hit]
    need(len(x)>=64,"underresolved")
    code=q[y,x]
    d=code/64.-dc
    expect=fb/z
    width=np.maximum(np.clip(2.*sigma,2./64.,.25),.004*expect)
    good=reliable(code,c[y,x])&(d>fb/4500.)&(d<fb/135.)&(np.abs(d-expect)<2.*width)
    first=np.flatnonzero(good)
    need(len(first)>=64,"limited_depth")
    xr=x[first]-code[first]/64.
    inside,depth,other=visible(table,pose,xr,y[first],1)
    same=inside&(side[first]==other)&(xr>0.)&(xr<q.shape[1])&(abs(d[first]-fb/np.maximum(depth,135.))<2.*width[first])
    keep=first[same]
    need(len(keep)>=64 and len(keep)>=.10*len(x),"limited_overlap")
    good[first]=same
    cell=side*36+6*((y-t)*6//(b+1-t))+(x-l)*6//(r+1-l)
    pop=np.bincount(cell,minlength=216)
    profile=np.column_stack((x,y,z))
    obs=d[keep]-expect[keep]
    _,w,mass=weights(obs/width[keep],cell[keep],pop,np.vstack((profile[good],profile[~good])))
    X=(x[keep]-cx)/fx
    Y=(y[keep]-cy)/fy
    xyz=np.column_stack((X,Y,np.ones(len(keep))))*(fb/d[keep])[:,None]
    a,h,Z=w@xyz
    floor=-fb*(X*table[0][0]+Y*table[0][1]+table[0][2])/table[1]
    high=np.count_nonzero(d[keep]>floor+sigma)
    u,v=fx*a/Z+cx,fy*h/Z+cy
    need(l<=u<=r and t<=v<=b and min(w)>0 and abs(w.sum()-1.)<1.e-8,"bad_weights")
    position=dict(xyz_mm=[float(a),float(h),float(Z)],u=float(u),v=float(v),
                  box=[int(k) for k in (l,t,r,b)],area=len(x),high=int(high),matched=len(keep),
                  effective=float(1./(w@w)),peak=float(w.max()),mass=mass,delta=float(np.median(obs)))
    need(distributed(dict(position=position)),"unbalanced")
    return position

def proposal(images,q,c,cam,location):
    need(location["found"] and valid_proof(location),"unverified_input")
    table,sd=base(q,c,cam,(np.asarray(location["n"]),location["plane_d"],location["sigma"]))
    edges=pair_seed(images,q,c,table,sd,location)
    pose,fit=dimensions(edges,table)
    need(fit["rms_px"]<3.,"weak_tangents")
    p=visible_sample(q,c,table,pose,sd)
    return p,dict(table=scene_dict(table),pose=pose.tolist(),sigma=sd,outline=fit)

def guard(location,p,model):
    overlap=box_iou(location["box"],p["box"])
    need(overlap>=.5,"changed_target")
    need(.9<p["xyz_mm"][2]/location["xyz_mm"][2]<1.1,"depth_disagreement")
    a=np.asarray(location["box"])
    b=np.asarray(p["box"])
    outside=np.max(np.r_[a[:2]-b[:2],b[2:]-a[2:]])
    if outside>5:
        need(overlap>=.7 and model["outline"]["rms_px"]<=1.,"uncertain_extension")

def decide(location,images,q,c,cam):
    info=dict(method=VERSION,found=location["found"],field_verified=False)
    if not location["found"]:
        return dict(info,route="reject",reason=location["reason"])
    need(valid_proof(location),"invalid_prior")
    try:
        point,model=proposal(images,q,c,cam,location)
        guard(location,point,model)
        return dict(info,route="resampled",position=point,model=model)
    except FAIL as exc:
        prior={k:location[k] for k in ("box","u","v","xyz_mm")}
        return dict(info,route="original",position=prior,reason=str(exc) or type(exc).__name__)

def locate(left,right,q,c,cam):
    camera_ok(cam)
    pair=left,right
    check_planes(pair,q,c)
    report=measured(q,c,cam,pair)
    return decide(report,pair,q,c,cam)
