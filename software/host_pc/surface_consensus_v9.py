"""Competing plane test for a weakly elevated target.

A high-contrast drawing is not a 3-D target. If the support-relative Q6
medians contradict an image shift, or a weak phase-only alignment lacks the
direct warp check, estimate residual binocular displacement over the whole
box versus a local annulus after symmetric band limiting. No new depth values.
"""
from statistics import NormalDist
import math,time
from surface_sparse_v9 import (np,cv2,Patch,locate as propose,valid_proof as coarse,FAIL,EXTRA)
METHOD="q6_consensus_v9.6"
ALPHA=.01
Z=NormalDist().inv_cdf(1.-ALPHA)


def challenged(r):
    if r.get("evidence")=="q6_aligned":
        m=r["match"]
        direct=m["avg"]>3. and m["avg"]>6.*max(.1,m["unc"]) and m["rho"]>.8 and m["blocks"]>=8
        return not direct
    if "optical" not in r:return False
    return r["optical"]["sep"]<=0. and r.get("phase",{}).get("central",0.)<=0.


def proof(d):
    a,b=d["whole"],d["ring"]
    if not all(min(t["n"],t["effective"])>=4. and t["n"]>=50 and .75<=t["rho"]<=1.000001
               and 0.<=t["sigma"] and math.isfinite(t["sigma"]) and abs(t["dx"])<=.65 and
               abs(t["vertical"])<=.45 and t["noise"]>0 for t in (a,b)):return False
    gap=a["dx"]-b["dx"]
    sd=math.hypot(a["sigma"],b["sigma"])
    return (math.isclose(d["delta"],gap,abs_tol=1.e-7) and math.isclose(sd,d["sd"],abs_tol=1.e-7)
            and gap>Z*max(.004,sd) and d["raw_count"]>=35 and d["sigma"]>=1./64. and
            d["filter_sigma_px"]==1. and d["one_sided_alpha"]==ALPHA)


def valid_proof(r):
    try:
        if not coarse(r):return False
        if not challenged(r):return "plane_check" not in r
        return proof(r["plane_check"])
    except (KeyError,ValueError,TypeError,OverflowError):return False


def confirm(candidate,q,c,cam,pair):
    if not candidate["found"]:return candidate
    if not challenged(candidate):return candidate
    try:
        coeff=tuple(cam[k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
        # Small finite support. No replacement of raw Q6, no gain fitted to a label.
        images=[cv2.GaussianBlur(x,(9,9),1.) for x in pair]
        area=Patch(q,c,images,coeff,np.asarray(candidate["plane_disp"]),candidate["sigma"],candidate["box"])
        d=area.register()
        d.update(filter_sigma_px=1.,one_sided_alpha=ALPHA)
        if not proof(d):raise ValueError("flat_or_ambiguous")
        return dict(candidate,plane_check=d)
    except FAIL as exc:
        return dict(found=False,kind="visible_surface",reason=str(exc) or type(exc).__name__,kernel=candidate["kernel"])


def locate(q,c,cam,pair):
    start=time.perf_counter()
    a=confirm(propose(q,c,cam,pair),q,c,cam,pair)
    return dict(a,ms=(time.perf_counter()-start)*1000.)

