"""Development-only second opinion on a *visible surface*, using measured Q6 rays.
Never replaces the live position, a fitted centre, any dimensions, or a PLY.
"""
import math
from area_center_v9 import FAIL,propose,estimate
from raw_surface_v9 import require
from surface_compete_v9 import valid_proof

METHOD="measured_area_v1"
BASE=("q6_component","binocular_hull","phase_component","phase_hull")


def eligible(loc):
    require(loc.get("found") and valid_proof(loc),"missing_position")
    require(loc.get("evidence") in BASE,"prior_already_stereo_aligned")


def check_result(data,loc,cam):
    eligible(loc)
    xyz=data["xyz_mm"]
    require(data["method"]==METHOD and len(xyz)==3 and all(math.isfinite(x) for x in xyz)
            and 135.<xyz[2]<4500.,"invalid_center")
    x,y,X,Y=loc["box"]
    u,v=data["u"],data["v"]
    require(x-.5<=u<=X+.5 and y-.5<=v<=Y+.5 and abs(cam["fx"]*xyz[0]/xyz[2]+cam["cx"]-u)<1e-6
            and abs(cam["fy"]*xyz[1]/xyz[2]+cam["cy"]-v)<1e-6,"invalid_projection")
    require(.5<=data["overlap"]<=1. and 0<=data["rms"]<2.5,"weak_contours")
    require(.75<=data["sampled_area"]<=1.,"limited_area")
    require(0.<data["maximum_weight"]<=1./32. and 64.<=data["effective"]<=data["matched"]+1e-5
            and 64<=data["matched"]<=data["pixels"]<=640*480,"concentrated_weights")
    require(abs(data["median_residual_px"])<=.125,"depth_disagreement")
    return data


def estimate_center(images,cam,loc):
    """Both cameras, surface certificate, rectified intrinsics and nothing else."""
    try:
        eligible(loc)
        l,r,q,c=images
        require(q.shape==(480,640),"different_raster")
        world,edges,pose,info=propose((l,r),q,c,cam,loc)
        evidence=estimate(q,c,loc,edges,world,pose,loc["sigma"])
        result=evidence.pop("results")["balanced"]
        return check_result(dict(result,method=METHOD,**info,**evidence),loc,cam)
    except FAIL as e:
        return dict(method=METHOD,reason=str(e) or type(e).__name__)

