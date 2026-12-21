"""Choose one of two detector proofs on a single physical OSC9 frame.

A fitted front face and a verified elevated area have different meanings.
The latter can report an observed point and ROI only. Neither reports
the invisible back, estimates dimensions, or replaces the FPGA result.
"""
from . import face_native,desk_position,measure
from .panels import need


def locate(f,geom,complement):
    front=face_native.current(f,geom)
    if (not complement or front.get("plane") is not None or
            front["reason"] in ("dim","locator_error","native_failure")):
        return dict(front,kernel="native")
    # identity() has validated the wire ID, Q6 format and every plane
    # address in the immutable, CRC-protected payload. Never take a
    # dimension, optical centre or a z prior from the FPGA's proposal.
    estimate=desk_position.position(measure.planes(f),measure.camera(geom),"full")
    need(not estimate.get("plane") and not estimate.get("box"),"unexpected_shape")
    if not estimate["surface"]["found"]:
        return dict(front,kernel="native",desk_rejection=estimate["reason"])
    # This is a second independent area detector, not an endorsement of
    # the hardware rectangle. Report disagreements instead of relabelling it.
    c=f["certificate"]
    iou=None
    if c["found"]:
        u,v,x,y=estimate["surface"]["roi"]
        i,j,X,Y=[c[k] for k in ("x0","y0","x1","y1")]
        common=max(0.,min(x,X)-max(u,i)+1.)*max(0.,min(y,Y)-max(v,j)+1.)
        total=(x-u+1.)*(y-v+1.)+(X-i+1.)*(Y-j+1.)-common
        need(total>0.,"invalid_bounds")
        iou=common/total
    return dict(estimate,kernel="desk",front_rejection=front["reason"],proposal_iou=iou,
                reason="verified_area",evidence=estimate["reason"])


def exact(meta,record,frame):
    if record is None or meta["source"]!="live" or meta["dim"] or meta["loc_error"] or not meta["loc_ok"]:
        return False
    _,src,v,_=record
    return bool(v.get("kernel")=="desk" and v.get("reason")=="verified_area" and
                v["surface"]["found"] and not v.get("box") and not v.get("plane") and
                src is frame and v["frame"]==meta["frame"])
