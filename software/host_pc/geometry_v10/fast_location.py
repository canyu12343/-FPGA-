"""Low-latency preview of a visible-surface centroid from trusted Q6 codes.

This runs after the primary detector and cannot create a detection. The
two-eye ring estimator already removes the ZNCC halo with a strict erosion.
Keep that native interior unchanged on marginal separation. Surface extent
inference is reserved for the large components and binocular hulls.
"""
from .rim_preview import (refine as edge,check_planes,camera_ok,valid_proof,
                          measured,need)
from time import perf_counter

VERSION="OSC9-fast-surface-1"

def refine(prior,images,q,c,cam):
    if prior["found"] and prior["evidence"]=="two_eyes_q6_ring":
        need(valid_proof(prior),"invalid_prior")
        return dict(method=VERSION,route="original",found=True,reason="preserve_eroded_core",
                    position={k:prior[k] for k in ("box","u","v","xyz_mm")},field_verified=False)
    return dict(edge(prior,images,q,c,cam),method=VERSION)

def preview(left,right,q,c,cam):
    t=perf_counter()
    camera_ok(cam)
    pair=left,right
    check_planes(pair,q,c)
    prior=measured(q,c,cam,pair)
    result=refine(prior,pair,q,c,cam)
    return prior,result,1000.*(perf_counter()-t)

def locate(left,right,q,c,cam):
    return preview(left,right,q,c,cam)[1]
