"""Geometry challenge for one eight-exposure VGA observation. No file or label inputs."""
import time
import numpy as np
from .. import field_rim, measure
from ..panels import need
from . import floor, walls, top


def shot(solver):
    start = time.perf_counter()
    try:
        box, proof = solver()
        need(box["accuracy_verified"] is False, "unexpected_certification")
        item = dict(box, evidence=proof)
    except measure.NUMERIC as exc:
        item = dict(reason=str(exc)[:100])
    return dict(item, ms=(time.perf_counter()-start)*1000.)


def combine(sides, lid):
    """A two-face observation is preferred if both say the same thing."""
    usable = [(k, v) for k, v in (("walls", sides), ("top", lid)) if "dims" in v]
    if not usable:
        return dict(reason="missing_views")
    if len(usable) == 2:
        delta = abs(np.log(np.asarray(sides["dims"])/lid["dims"]))
        shift = np.linalg.norm(np.asarray(sides["xyz"])-lid["xyz"])
        if max(delta) >= np.log(1.06) or shift > .03*min(sides["rig_range_mm"], lid["rig_range_mm"]):
            return dict(reason="independent_fits_disagree")
    source, row = usable[0]
    return dict({k: v for k, v in row.items() if k not in ("evidence", "ms")},
                method=source, dual_support=len(usable) == 2)


def run(frames, cam, backgrounds=()):
    start = time.perf_counter()
    try:
        chart, support = floor.estimate(frames, cam)
        eyes = field_rim.data8(frames)[:2]
    except measure.NUMERIC as exc:
        support = dict(reason=str(exc)[:100])
        sides = lid = dict(support, ms=0.)
    else:
        sides = (shot(lambda: walls.solve(chart, support, frames, eyes, backgrounds))
                 if backgrounds else dict(reason="no_reference", ms=0.))
        lid = shot(lambda: top.solve(chart, frames, eyes))
    combined = combine(sides, lid) if "reason" not in support else dict(support)
    combined["ms"] = (time.perf_counter()-start)*1000.
    return dict(walls=sides, top=lid, combined=combined, floor=support)


def sensitivity(row, origin, other):
    """Alternative *scale at the object centre*, after preserving all observations.

    Diagnostic only. A disparity-origin change is not exactly a rigid
    similarity. Quantify and bound the discrepancy in both eyes explicitly.
    """
    need("dims" in row and row["accuracy_verified"] is False, "unavailable")
    need(all(origin[k] == other[k] for k in ("cx", "cy", "fx", "fy")), "different_rays")
    fb = origin["baseline_mm"]*origin["fx"]
    delta = origin["d_cx"]-other["d_cx"]
    divisor = fb+delta*row["xyz"][2]
    need(divisor > 0., "negative_depth")
    scale = other["fx"]*other["baseline_mm"]/divisor
    model = measure.geometry(np.asarray(row["dims"])*scale,
                             np.asarray(row["corners"])*scale, other)
    discrepancy = max(np.max(np.linalg.norm(np.asarray(model[k])-row[k], axis=1))
                      for k in ("left", "right"))
    need(discrepancy < .25, "nonrigid_hypothesis")
    return model, dict(approximation="centre_similarity", scale=scale,
                       max_error_px=float(discrepancy), diagnostic_only=True)
