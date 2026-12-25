"""Single-frame offline position. Measure only the *visible* surface.

This module takes no labels or range hints. A pose may partition the RAW
pixels, but the only returned XYZ is a convex combination of observed Q6
points on common faces. A separate, stricter test is mandatory when reopening
an object the v9 locator had declined. No result here authorises dimensions.
"""
from silhouette_seed_v10 import (check_planes,seed,box_iou,FAIL,np,need,reliable)
from pose_start_v10 import begin
from surface_compete_v9 import locate as measured,valid_proof
from relief_pair_v10 import diagnostics
from contest_geometry_v9 import camera_ok
from metrology_v9 import measure_box_v9

METHOD="binocular_sample_position_10.1"

def distributed(t):
    p=t["position"]
    return (p["effective"]>=64 and p["mass"]>=2./3. and p["peak"]<=1./32.
            and p["matched"]>=64 and p["matched"]>=.10*p["area"]
            and abs(p["delta"])<=.125 and p["high"]>=16)

def raised(t,seed_info):
    """Return an explicit reason. No interpretation as a probability."""
    desk=seed_info["desk"]
    photo=t["photo"]
    depth=t["depth"]
    if desk.get("correlation",0.)<.8 or desk.get("support",0.)<.7:return "unregistered"
    if abs(desk["shift_y_px"])>=.5 or abs(photo["vertical"])>.25:return "vertical_error"
    if photo["contrast"]<12. or photo["edges"]<36:return "boundary"
    up,down,both=photo["flank"]
    if min(up[0]-up[1],down[0]-down[1])<=0.:return "opposite_flanks"
    if both[0]<max(3.*both[1],2.*desk["sigma_px"],1./32.):return "weak_relief"
    if depth["raw"]<=1./64. or depth["center"]<=1./64. or depth["positive"]<.60:
        return "flat_q6"
    if (depth["tiles"]<4 or 2*depth["occupied"]<=depth["tiles"] or depth["raised"]<16
            or depth["coverage"]<.12):return "sparse_depth"
    return None


def choice(loc,options):
    veto={}
    for name in ("observed","outline"):
        if name not in options:continue
        h,t=options[name]
        if "position" not in t:
            veto[name]=t.get("reason","no_position")
            continue
        if not distributed(t):
            veto[name]="unbalanced"
            continue
        p=t["position"]
        if loc["found"]:
            if box_iou(loc["box"],p["box"])<.25:
                veto[name]="different_object"
                continue
            if not .85<p["xyz_mm"][2]/loc["xyz_mm"][2]<1.15:
                veto[name]="changed_range"
                continue
            route="resampled"
        else:
            reason=raised(t,h)
            if reason:
                veto[name]=reason
                continue
            route="recovered"
        return dict(method=METHOD,found=True,route=route,source=name,position=p,skipped=veto)
    if loc["found"]:
        p={a:loc[a] for a in ("box","xyz_mm","u","v")}
        return dict(method=METHOD,found=True,route="original",source="v9",position=p,skipped=veto)
    return dict(method=METHOD,found=False,route="reject",source="none",skipped=veto)

def first_measurement(images,q,c,cam):
    clean=np.where(reliable(q,c),q,65535).astype("<u2")
    try:return measure_box_v9(*images,clean,conf_u8=c,numeric="cached",**cam)
    except FAIL as e:return dict(valid=False,reject_reason=str(e) or type(e).__name__)

def candidates(images,q,c,cam,loc,prior):
    for name in ("observed","outline"):
        if name=="observed" and not prior.get("valid"):continue
        try:
            if name=="observed":h=begin(images,q,c,cam,prior)
            else:h=seed(images,q,c,cam,loc)
            p=diagnostics(images,q,c,h,h["start"])
            yield name,(h,p)
        except FAIL as e:
            yield name,({},dict(reason=str(e) or type(e).__name__))

def solve(left,right,q,c,cam):
    camera_ok(cam)
    images=(left,right)
    check_planes(images,q,c)
    loc=measured(q,c,cam,images)
    if loc["found"]:need(valid_proof(loc),"unverified_original")
    prior=first_measurement(images,q,c,cam)
    opts={}
    for name,pair in candidates(images,q,c,cam,loc,prior):
        opts[name]=pair
        result=choice(loc,opts)
        if result["source"]==name:break
    return choice(loc,opts),loc,prior,opts
