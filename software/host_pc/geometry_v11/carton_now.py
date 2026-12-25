"""One-exposure parcel localization for the operator. No carry-over or size prior."""
import numpy as np
import cv2
from udp_contest_v9 import DTYPE,reliable
from . import facet_edges as edge, measure, panels as p, upright
from .panels import need


def front(pts,data,cam):
    """Prove the current visible face independently of the far boundary."""
    q,c=data[2:]
    left=p.project(pts,cam)
    right=p.project(pts,cam,1)
    for poly in (left,right):
        need(np.isfinite(poly).all() and np.all(poly>=3.) and
             np.all(poly<np.array(q.shape[::-1])-3.),"clipped_stereo")
    mask=np.zeros(q.shape,"u1")
    cv2.fillConvexPoly(mask,np.rint(left).astype("i"),1)
    core=cv2.erode(mask,np.ones((9,9),"u1"),borderValue=0)
    y,x=np.nonzero(core)
    hit=reliable(q[y,x],c[y,x])
    need(len(y)>=80 and hit.sum()>=max(40,.2*len(y)),"sparse_face")
    x,y=x[hit],y[hit]
    ray=p.rays(np.column_stack((x,y)),cam)
    ex,ey=pts[[1,3]]-pts[0]
    normal=p.unit(np.cross(ex,ey))
    need(abs(pts[0]@normal)>1.,"grazing")
    expected=cam["fx"]*cam["baseline_mm"]*(ray@normal)/(pts[0]@normal)
    ok=np.abs(q[y,x]/64.-cam["d_cx"]-expected)<1.
    need(ok.sum()>=max(40,.55*len(x)),"front_disagrees")
    xy=np.column_stack((x[ok],y[ok]))
    bins=np.clip((3.*(xy-left.min(0))/np.maximum(1.,np.ptp(left,axis=0))).astype(int),0,2)
    occupied=np.bincount(bins[:,0]+3*bins[:,1],minlength=9).reshape(3,3)>=3
    need(occupied.sum()>=5 and occupied.any(0).all() and occupied.any(1).all(),"partial_front")
    xyz=pts.mean(0)
    plane=dict(corners=pts.tolist(),left=left.tolist(),right=right.tolist(),xyz=xyz.tolist(),
               observed=[float(np.linalg.norm(v)) for v in (ex,ey)])
    region=np.r_[np.floor(left.min(0)),np.ceil(left.max(0))].astype(int)
    pos=dict(found=True,roi=region.tolist(),xyz=xyz.tolist(),uv=p.project(xyz,cam).tolist(),
             range_mm=float(np.linalg.norm(xyz)))
    return dict(surface=pos,plane=plane,face_support=int(ok.sum()))


def locate(data,cam):
    desk,sd=edge.table_fit(data,cam)
    # Prefer a full rectangular face over an arbitrary planar patch of its printing.
    # Do not search successively smaller patches when the rear edge is weak.
    base=next(upright.light(data,cam,desk),None)
    source="light"
    if base is None:
        base=next(upright.depth(data,cam,desk,sd),None)
        source="depth"
    need(base is not None,"no_wall_candidate")
    O,R,step,(left,right,top)=base
    u,n,w=R.T
    seed=np.array([O+left*u,O+right*u,O+right*u+top*n,O+left*u+top*n])
    first={}
    if source=="light":
        try:first=front(seed,data,cam)
        except measure.NUMERIC:pass
    try:
        box,info=edge.proposal(data,cam,base,"ridge")
        pts=np.array(box["corners"])
        # A shorter interior printed line may pass the lid test by accident.
        # The recovered front must still span its independent front seed.
        span=(pts[[0,2]]-O)@u
        need(span[0]<=left+.10*(right-left) and span[1]>=right-.10*(right-left),"interior_stripe")
        first=front(pts[[0,2,3,1]],data,cam)
        box,fit=upright.roof(data,cam,desk,box)
        checks=edge.assess(box,data,cam,desk,sd)
        verified=front(np.array(box["corners"])[[0,2,3,1]],data,cam)
        return dict(method="carton",proposal=source,reason="verified_carton",box=box,
                    checks=dict(info,lid_fit=fit),**verified,**checks)
    except measure.NUMERIC as exc:
        return dict(method="carton",proposal=source,reason=str(exc)[:60],**first)


def analyze(meta,data):
    if meta["dim"]:return dict(method="carton",reason="dim")
    if not meta["loc_ok"] or meta["loc_error"]:return dict(method="carton",reason="locator_fault")
    try:return locate(data,meta["cam"])
    except measure.NUMERIC as exc:return dict(method="carton",reason=str(exc)[:60])


def decoded(raw):
    return measure.planes(np.frombuffer(raw,DTYPE).reshape(480,640))
