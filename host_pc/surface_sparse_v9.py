"""Shared desk, bounded local crops and independently verified Q6 locations."""
from observation_map_v9 import np,cv2,table,uv0,weak,STEP
from surface_ops_v9 import native
from surface_window_v9 import Patch,check_component
from surface_realtime_v9 import (null_ok,separated,supported,valid_proof,FAIL,larger,measured_hull,base,
                                 contours,full_contours,time)
from contest_geometry_v9 import camera_ok
EXTRA=("plane_delta_v9","surface_realtime_v9","surface_ops_v9","observation_map_v9","surface_window_v9")
METHOD="q6_binocular_v9.5"


def hull(q,c,pair,scene,p,sigma,support,edges,first):
    path=edges[0]["path"]
    box=np.r_[path.min(0),path.max(0)].astype(int)
    if first and not larger(first,box):return None
    region=Patch(q,c,pair,scene[3],p,sigma,box,path)
    stats=region.shift()
    ok=null_ok(stats)
    d=None
    if stats["effect_px"]<.125 or not ok:
        if not ok and stats["rise"]>1.:return None
        d=region.register()
        if not (ok and separated(d)) and not supported(d):return None
    out=measured_hull(q,c,scene,edges,p,sigma,support,stats)
    if d:
        out["phase"]=d
        if not ok:
            out["evidence"]="phase_hull"
            out["coarse"]=out.pop("optical")
    return out


def project_roi(q,c,pair,scene,p,sigma,rect):
    """A complete eye pair in a crop. Do not subtract a disparity from both cameras."""
    fx,fy,cx,cy,B,dc=scene[3]
    x,y,w,h=rect
    if min(w,h)<5 or max(w,h)>180:return
    disp=p[0]*(x+w*.5-cx)/fx+p[1]*(y+h*.5-cy)/fy+p[2]+dc
    margin=int(min(96,max(5,disp*1.3)))
    u,v=max(0,x-32-margin),max(0,y-32)
    sl=np.s_[v:y+h+32,u:x+w+32]
    local=(*scene[:3],(fx,fy,cx-u,cy-v,B,dc))
    edges=full_contours([a[sl] for a in pair],q[sl],c[sl],local,sigma)
    for k in edges:
        k["path"]+=[u,v]
        k["center"]+=[u,v]
    return edges


def select(q,c,cam,pair):
    camera_ok(cam)
    if (q.ndim!=2 or q.shape!=c.shape or q.dtype!="<u2" or c.dtype!="u1" or
            pair is None or len(pair)!=2 or any(im.shape!=q.shape or im.dtype!="u1" for im in pair)):
        raise ValueError("need_rectified_pair")
    coeff=tuple(float(cam[k]) for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    p,sigma,far,support,b=table(q,c,coeff)
    common=dict(found=True,kind="visible_surface",support=support,n=(-p/np.linalg.norm(p)).tolist(),
                plane_d=b,plane_disp=p.tolist(),sigma=sigma)
    raw=uv0(q,c,coeff,p,sigma,far,pair)
    seeds=[]
    best=None
    if raw:
        best=check_component(q,c,pair,cam,coeff,p,sigma,dict(common,**raw))
        x0,y0,x1,y1=raw["box"]
        if best and raw["points"]*4>.6*(x1-x0+1)*(y1-y0+1):return best
        seeds.append((x0,y0,x1-x0+1,y1-y0+1))
    if not raw or not best:
        try:
            alt,masks=weak(q,c,coeff,p,sigma,b,pair)
            if alt:return dict(common,evidence="two_eyes_q6_ring",**alt)
            if masks:
                seeds.extend(tuple(int(x)*STEP for x in cv2.boundingRect(m)) for m in masks[:2])
        except FAIL:pass
    scene,_=base(q,c,cam,(-p/np.linalg.norm(p),b,sigma))
    try:
        edges=contours(pair,q,c,cam,p,sigma)
        a=hull(q,c,pair,scene,p,sigma,support,edges,best)
        if a:return a
        seeds.insert(0,cv2.boundingRect(edges[0]["path"].astype("i")))
    except FAIL:pass
    if best:return best
    centers=[]
    for x,y,w,h in seeds:
        point=np.array([x+.5*w,y+.5*h])
        if any(np.linalg.norm(point-a)<.5*max(w,h) for a in centers):continue
        if len(centers)>=2:break
        centers.append(point)
        try:
            edges=project_roi(q,c,pair,scene,p,sigma,(x,y,w,h))
            if edges:
                hit=hull(q,c,pair,scene,p,sigma,support,edges,None)
                if hit:return hit
        except FAIL:pass
    raise ValueError("no_binocular_elevation")


def locate(q,conf,cam,pair):
    start=time.perf_counter()
    try:
        result=select(q,conf,cam,pair)
        if not valid_proof(result):raise ValueError("no_valid_surface")
    except FAIL as e:
        result=dict(found=False,kind="visible_surface",reason=str(e) or type(e).__name__)
    return dict(result,ms=(time.perf_counter()-start)*1000.,kernel="win64" if native() else "reference")
