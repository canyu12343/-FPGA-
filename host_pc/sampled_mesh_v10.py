"""Reconstruct and verify a weighted visible centroid from RAW code identities.

This is a second implementation of sample selection. It uses an independent
raster traversal and verifies the full moment before issuing the mesh. Only
vertices actually emitted by the camera depth path are ever triangulated.
"""
from silhouette_seed_v10 import np,cv2,need,unpack,reliable
from area_center_v9 import visible,weights
from contest_mesh_v9 import VERTEX,triangles,_encode
from raw_surface_v9 import masks,vertices
from position_fit_v10 import METHOD

def verify_measurements(records,left,q,c,cam):
    fx,fy,cx,cy,B,dc=(cam[k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    x,y=records["u"].astype(int),records["v"].astype(int)
    need(np.all(x<q.shape[1]) and np.all(y<q.shape[0]) and np.all(np.diff(y*q.shape[1]+x)>0),
         "wrong_raster_order")
    need(np.array_equal(records["q"],q[y,x]) and np.array_equal(records["gray"],left[y,x])
          and np.all(reliable(q[y,x],c[y,x])) and np.array_equal(records["conf"],c[y,x]),"different_code")
    den=q[y,x]/64.-dc
    need(np.all(den>0.),"nonpositive_depth")
    xyz=np.column_stack(((x-cx)/fx,(y-cy)/fy,np.ones(len(x))))*(fx*B/den)[:,None]
    need(np.allclose(xyz,records["xyz"],rtol=8.e-8,atol=.00001),"different_xyz")
    return xyz


def observed(samples,table,pose,sigma,reported):
    left,right,q,c=samples
    fx,fy,cx,cy,B,dc=table[-1]
    fb=fx*B
    a,b,A,D=reported["box"]
    need(0<=a<A<q.shape[1] and 0<=b<D<q.shape[0] and (A-a)*(D-b)<q.size//2,"bad_roi")
    # Raster traversal explicitly starts at the published inclusive bounds.
    yy,xx=np.mgrid[b:D+1,a:A+1]
    hit,z,face=visible(table,pose,xx.ravel(),yy.ravel(),0)
    x,y=xx.ravel()[hit],yy.ravel()[hit]
    z=z[hit]
    face=face[hit]
    need(len(x)==reported["area"],"projection_area_mismatch")
    ray=np.column_stack(((x-cx)/fx,(y-cy)/fy,np.ones(len(x))))
    raw=q[y,x]
    d=raw/64.-dc
    true_ray=fb/z
    tol=np.maximum(.004*true_ray,np.clip(2.*sigma,2./64.,.25))
    good=reliable(raw,c[y,x])&(d>fb/4500.)&(d<fb/135.)&(abs(d-true_ray)<2.*tol)
    xr=x-raw/64.
    rhs,depth,side=visible(table,pose,xr,y,1)
    good&=rhs&(side==face)&(xr>0.)&(xr<q.shape[1])&(abs(d-fb/np.maximum(depth,135.))<2.*tol)
    i=np.flatnonzero(good)
    need(len(i)==reported["matched"] and len(i)>=64,"support_mismatch")
    cell=face*36+6*((y-b)*6//(D+1-b))+(x-a)*6//(A+1-a)
    pop=np.bincount(cell,minlength=216)
    profile=np.column_stack((x,y,z))
    resid=d-true_ray
    _,w,mass=weights(resid[i]/tol[i],cell[i],pop,np.vstack((profile[i],profile[~good])))
    raw_xyz=ray[i]*(fb/d[i])[:,None]
    require_metrics=[np.allclose(w@raw_xyz,reported["xyz_mm"],atol=1.e-6,rtol=1.e-9),
                     abs(reported["mass"]-mass)<1.e-8,abs(reported["effective"]-1./(w@w))<1.e-6,
                     abs(reported["peak"]-w.max())<1.e-8,abs(reported["delta"]-np.median(resid[i]))<1.e-8,
                     min(w)>0,abs(np.sum(w)-1.)<1.e-8]
    need(all(require_metrics),"observed_centroid_mismatch")
    v=np.empty(len(i),VERTEX)
    v["u"],v["v"],v["side"],v["q"]=x[i],y[i],face[i],raw[i]
    v["xyz"],v["gray"],v["conf"]=raw_xyz,left[y[i],x[i]],c[y[i],x[i]]
    # These flags select subsets of the same original vertices. Neither
    # a predicted depth nor a fitted plane is written into an observation.
    floor=-(ray[i]@table[0])*(fb/table[1])
    foreground=d[i]-floor
    need(int((foreground>sigma).sum())==reported["high"],"height_vote_mismatch")
    inner=np.abs(resid[i])<=np.clip(2.*sigma,.0625,.25)
    strict=inner&(foreground>2.5*sigma)
    return v,w,dict(all=np.ones(len(v),bool),inliers=inner,raised=strict)


def fallback(samples,loc,cam):
    # Keep existing full-resolution support when no stable pose is available.
    # In this case no face classification or triangulation is inferred.
    left,right,q,c=samples
    if not loc.get("found"):return np.empty(0,VERTEX)
    sl,m=masks(left,right,q,c,cam,loc)
    old=vertices(left,q,c,cam,sl,m["confirmed"])
    v=np.zeros(len(old),VERTEX)
    for k in old.dtype.names:v[k]=old[k]
    v["side"]=255
    return v


def reconstruct(samples,cam,result,detail):
    need(result["method"]==METHOD,"unknown_position")
    left,_,q,c=samples
    name=result["source"]
    if name not in ("observed","outline"):
        v=fallback(samples,detail["location"],cam)
        verify_measurements(v,left,q,c,cam)
        return v,None,{"prior":np.ones(len(v),bool)}
    record=detail["options"][name]
    s=record["seed"]
    table=unpack(s["table"])
    pose=np.array(record["poses"][result["selected"]])
    v,w,layers=observed(samples,table,pose,s["sigma"],result["position"])
    verify_measurements(v,left,q,c,cam)
    return v,w,layers


def mesh(v,shape,cam):
    if len(v)<4 or (v["side"]==255).any():return np.empty((0,3),"<i4")
    ids=triangles(v,*shape,cam["fx"],cam["fy"],cam["fx"]*cam["baseline_mm"])
    for key in ("u","v","side"):
        need(np.all(np.ptp(v[key][ids],axis=1)<=(0 if key=="side" else 1)),"nonlocal_face")
    return ids


def encode(v,ids):
    stats=dict(vertices=len(v),triangles=len(ids))
    return _encode(v,ids,stats)[0]
