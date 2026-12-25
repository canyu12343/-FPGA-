"""Q6 location. One validated surface per frame. No prior frame, centre or object size."""
from surface_select_v9 import (np,cv2,time,reliable,original,observe,null_ok,plane,base,contours,
                               coherence,alternative,larger,measured_hull,valid_proof as original_proof)
from plane_delta_v9 import measure
from tangent_cuboid_v9 import contours as full_contours

EXTRA=("plane_delta_v9",)
METHOD="q6_binocular_v9.4"
FAIL=(ValueError,np.linalg.LinAlgError,cv2.error,FloatingPointError)


def supported(d):
    """One dense-template confirmation or two optical estimates of a weak interior."""
    if not d or "inside" not in d:return False
    a=d["inside"]
    z=d["inner"]/max(.004,d["se"])
    full=d["delta"]/max(.004,d["sd"])
    return bool(d["raw_count"]>=50 and d["central"]>.50*d["sigma"] and
                a["effective"]>=4 and a["rho"]>.85 and
                ((z>3.5 and full>3.5) or (z>6. and full>0.)) and
                abs(d["inner"]-d["central"])<=max(3*d["sigma"],.5*d["central"]))


def separated(s):
    # An aligned interior can veto a marginal edge response even though the
    # silhouette gradient on its own was sufficiently strong.
    if not s:return False
    return bool("inside" not in s or s["inside"]["rho"]<.90 or
                s["inside"]["effective"]<4 or s["inner"]>2.*max(.004,s["se"]))


def valid_proof(r):
    kind=r.get("evidence")
    if kind in ("phase_component","phase_hull"):
        if kind=="phase_hull" and (r["occupied"]<8 or r["points"]<40 or r["elevated"]<12):return False
        return supported(r.get("phase"))
    if not original_proof(r):return False
    if kind=="binocular_hull" and r["optical"]["effect_px"]<.125:
        return separated(r.get("phase"))
    return True


def component(q,c,cam,pair,first,p,sigma):
    box=first["box"]
    x,y,X,Y=box
    if first["points"]*4>.6*(X-x+1)*(Y-y+1):
        try:
            match=coherence(pair,q,c,cam,p,sigma,box)
            if alternative(match) and match["avg"]>3.:
                return dict(first,match=match,evidence="q6_aligned")
        except FAIL:pass
    try:
        stats=observe(pair,q,c,cam,p,sigma,box)
        if null_ok(stats):return dict(first,optical=stats,evidence="q6_component")
        match=coherence(pair,q,c,cam,p,sigma,box)
        if alternative(match):return dict(first,match=match,evidence="q6_aligned")
        if stats["effect_px"]>0 and stats["rise"]<1.:
            d=measure(pair,q,c,cam,p,sigma,box)
            if supported(d):return dict(first,phase=d,evidence="phase_component")
    except FAIL:pass


def silhouette(q,c,cam,pair,scene,p,sigma,support,edges,first):
    path=edges[0]["path"]
    box=np.r_[path.min(0),path.max(0)].astype(int)
    if first and not larger(first,box):return None
    stats=observe(pair,q,c,cam,p,sigma,box,silhouette=path)
    ok=null_ok(stats)
    phase=None
    if stats["effect_px"]<.125 or not ok:
        if stats["rise"]>1. and not ok:return None
        phase=measure(pair,q,c,cam,p,sigma,box,path)
        if not (ok and separated(phase)) and not supported(phase):return None
    out=measured_hull(q,c,scene,edges,p,sigma,support,stats)
    if phase:
        out.update(phase=phase)
        if not ok:
            out["evidence"]="phase_hull"
            out["coarse"]=out.pop("optical")
    return out


def consider(q,c,cam,pair,first):
    if first.get("evidence")=="two_eyes_q6_ring" and valid_proof(first):return first
    confirmed=None
    if first["found"]:
        p=np.asarray(first["plane_disp"])
        sigma,b,support=first["sigma"],first["plane_d"],first["support"]
        confirmed=component(q,c,cam,pair,first,p,sigma)
        x,y,X,Y=first["box"]
        if confirmed and first["points"]*4>.60*(X-x+1)*(Y-y+1):return confirmed
    else:
        p,sigma,_,support,b=plane(q,c,cam)
    scene,_=base(q,c,cam,(-p/np.linalg.norm(p),b,sigma))
    try:
        edges=contours(pair,q,c,cam,p,sigma)
        hit=silhouette(q,c,cam,pair,scene,p,sigma,support,edges,confirmed)
        if hit:return hit
    except FAIL:pass
    if confirmed:return confirmed
    # At long range one half-resolution cell may be wider than the visible side.
    # For small or missing seeds, try a native raster before declining the reading.
    try:
        edges=full_contours(pair,q,c,scene,sigma)
        hit=silhouette(q,c,cam,pair,scene,p,sigma,support,edges,None)
        if hit:return hit
    except FAIL:pass
    return dict(found=False,kind="visible_surface",reason="no_binocular_elevation" if first["found"] else first["reason"])


def locate(q,conf,cam,pair):
    start=time.perf_counter()
    try:
        if pair is None or len(pair)!=2 or any(im.shape!=q.shape or im.dtype!="u1" for im in pair):
            raise ValueError("need_rectified_pair")
        result=consider(q,conf,cam,pair,original(q,conf,cam,pair))
        if result["found"] and not valid_proof(result):raise ValueError("no_valid_surface")
    except FAIL as e:
        result=dict(found=False,kind="visible_surface",reason=str(e) or type(e).__name__)
    return dict(result,ms=(time.perf_counter()-start)*1000.)
