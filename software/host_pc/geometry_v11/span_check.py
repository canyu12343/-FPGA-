"""Test whether the two independent pose fits can share physical dimensions.

First order consistency test only. It cannot establish a parcel's identity.
"""
import numpy as np
from .panels import need


def independent(bundle,cam):
    rec=bundle[1]
    model=bundle[3]
    theta=np.asarray(model["fit"],float)
    s=np.asarray(model["stats"]["uncertainty"],float)
    need(theta.shape==(6,) and s.shape==(7,) and np.isfinite(s).all(),"invalid_covariance")
    from . import reference
    center,_=reference.pose(theta,reference.unpack(rec["table"]))
    # Two independent edge locations quantized at pixel centres give
    # 2/12 px^2. A shared code has 1/12 Q6^2. Include the larger local
    # fit/sandwich uncertainty already computed by the optical optimizer.
    mm_per_pixel=float(center[2]/cam["fx"])
    relative=mm_per_pixel/(64.*cam["baseline_mm"])
    lengths=theta[3:6]
    var=s[3:6]**2 + mm_per_pixel**2/6.+(relative*lengths)**2/12.
    order=np.r_[np.argsort(-lengths[:2]),2]
    return lengths[order],var[order]


def consistency(a,b,cam):
    x,u=independent(a,cam)
    y,v=independent(b,cam)
    delta=np.abs(x-y)/np.sqrt(u+v)
    need(np.isfinite(delta).all(),"invalid_covariance")
    return dict(discrepancy=delta.tolist(),compatible=bool(np.max(delta)<=3.))
