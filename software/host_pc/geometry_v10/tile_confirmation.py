"""Conservative validation of untrusted hardware hints on the same Q6 raster."""
from .tile_gate import verify,FAIL,check_planes,camera_ok,np
from .fast_location import refine

def packet(hints,shape):
    if len(hints)>4:raise ValueError("too_many_hints")
    prev=shape[0]*shape[1]
    for i,r in enumerate(hints):
        x,y,X,Y=r["box"]
        a=r["tiles"]
        if not (all(type(t) is int for t in (x,y,X,Y,a)) and 8<=x<X<shape[1]-8 and 8<=y<Y<shape[0]-8 and
                (x|y|(X+1)|(Y+1))%8==0 and 4<=a<=prev and a*64<=(X+1-x)*(Y+1-y)):
            raise ValueError("hint_range")
        if r in hints[:i]:raise ValueError("duplicate_hint")
        prev=a

def confirm_hints(l,r,q,c,cam,cfg,hints):
    """Never accept a frame error or a hint with stale frame/epoch upstream.

    Recheck the per-pixel support from the original camera images. A stable
    positive signal in the eroded, measured core is required even when a
    photometric test on the silhouette was significant.
    """
    check_planes((l,r),q,c)
    camera_ok(cam)
    packet(hints,q.shape)
    rejected=[]
    for row in hints:
        try:
            p,v=verify((l,r),q,c,cam,cfg,row["box"])
            if v["effective"]<32.:raise ValueError("insufficient_weight")
            if v["sep"]<=3.*cfg["sigma_px"]:raise ValueError("weak_interior_relief")
            estimate=refine(p,(l,r),q,c,cam)
            if not estimate["found"] or estimate["field_verified"]:raise ValueError("invalid_result")
            return dict(found=True,position=estimate["position"],route=estimate["route"],
                        method="tile_confirmation_v10",observed=v,evidence=p["evidence"],
                        declined=rejected,field_verified=False)
        except FAIL as exc:
            rejected.append(str(exc) or type(exc).__name__)
    return dict(found=False,reason="no_confirmed_window",declined=rejected,field_verified=False)
