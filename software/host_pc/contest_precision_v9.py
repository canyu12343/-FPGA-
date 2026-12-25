"""Dimension publication decisions, separated from estimation and ground truth.

A local linearization is a sensitivity check only. The multiplier accounts
for simultaneous inspection of L/W/H/V under the nominal Gaussian model.
No field confidence claim follows from it: common-mode bias, calibration,
textures and edge occlusions are not covered.
"""
from statistics import NormalDist
import math

VERSION="OSC9-geometry-1"
FACTOR=NormalDist().inv_cdf(1-.05/(2*4))
AXES=("L","W","H","V")


def budget(depth):
    if not math.isfinite(depth) or depth<=0:raise ValueError("invalid_depth")
    return 1. if depth<750 else 1.5 if depth<1500 else 2. if depth<2500 else 3.


def check_scale(depth,sigma):
    threshold=budget(depth)
    if len(sigma)!=4 or any(not math.isfinite(s) or s<=0 for s in sigma):
        raise ValueError("invalid_uncertainty")
    worst=max(range(4),key=lambda k:sigma[k])
    stress=FACTOR*sigma[worst]
    return dict(version=VERSION,conditional=True,depth_mm=float(depth),axes=list(AXES),
                sensitivity_pct=[float(s) for s in sigma],multiplier=FACTOR,limit_pct=threshold,
                highest=AXES[worst],stress_pct=float(stress),within=bool(stress<threshold))


def reason_for(m,action):
    veto=m.get("fit",{}).get("veto",())
    for reason in ("unresolved_width","underresolved_width","raw_depth","raw_roof","roof_support",
                   "thin_side_without_roof","unresolved_height","uncertainty","optical_fit_unavailable","geometry"):
        if reason in veto:return reason
    return action.get("reject_reason") or m.get("reject_reason") or "solver_veto"


def screen(m,shape):
    """Additional veto only. Refuse any unverified or missing sensitivity."""
    from temporal_v7 import measurement_gate
    gate=measurement_gate(m,shape)
    if not (gate.get("valid") and m.get("publishable")):
        return dict(reason=reason_for(m,gate))
    try:
        fit=m["fit"]
        q=check_scale(fit["observed_depth"]["depth_mm"],fit["statistics"]["sigma_pct"])
    except (IndexError,KeyError,ValueError,TypeError,OverflowError):
        return dict(reason="missing_precision")
    return dict(precision=q,**({} if q["within"] else {"reason":"joint_sensitivity"}))
