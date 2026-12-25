"""One stereo burst to metrics. No file, sample identifier or nominal pose inputs."""
import time
import numpy as np
from .. import field_corner, field_rim, field_solve, measure
from ..field_lab import floor, solve as baseline, top, walls
from ..panels import need
from . import bundle, facets


def refine(chart, frames, eyes, original):
    """Adjust the rigid model only with native evidence and a stereo challenge."""
    need("dims" in original, "no_seed")
    q, valid = field_corner.observed(frames)
    candidate, fit = bundle.adjust(chart, eyes, q, valid, original)
    need(fit["lines"] >= 5 and fit["pixel_shift"] <= 4., "outside_local_basin")
    need(fit["native_after_px"] <= min(.28, fit["native_before_px"]+.045)
         and fit["optical_after_px"] < fit["optical_before_px"], "no_reprojection_gain")
    if original["method"] == "top":
        proof = top.roof_patch(chart, (q, valid), candidate)
        need(fit["tiles"][0] > 0, "no_interior_lid")
    else:
        proof = field_solve.witness(candidate["corners"], frames, chart.cam)
    return candidate, dict(fit=fit, witness=proof)


def select(seed, facets_only, refined=None):
    """Prefer independent measured support. No sample-by-sample choice using labels."""
    usable = "dims" in seed
    other = "dims" in facets_only
    if not usable and (seed.get("reason") == "independent_fits_disagree" or not other):
        return dict(reason=seed.get("reason", "missing_views"))
    if usable and other:
        delta = np.max(abs(np.log(np.asarray(seed["dims"])/facets_only["dims"])))
        move = np.linalg.norm(np.asarray(seed["xyz"])-facets_only["xyz"])
        if delta > np.log(1.08) or move > .03*seed["rig_range_mm"]:
            return dict(reason="competing_methods")
    adjusted = usable and refined and "dims" in refined
    data = (refined if adjusted else seed) if usable else facets_only
    # A reference-based pair and a reference-free pair use the same native
    # data. Do not represent this agreement as two independent measurements.
    return dict({k: v for k, v in data.items() if k not in ("ms", "evidence")},
                method=seed["method"] if usable else "facets",
                unassisted_check=bool(usable and other), adjusted=bool(adjusted),
                dual_support=bool(seed.get("dual_support", False)))


def run(frames, cam, backgrounds=()):
    start = time.perf_counter()
    try:
        chart, support = floor.estimate(frames, cam)
        eyes = field_rim.data8(frames)[:2]
    except measure.NUMERIC as exc:
        support = dict(reason=str(exc)[:100])
        pair = lid = direct = adjusted = dict(support, ms=0.)
        earlier = unassisted = selected = plain = dict(support)
    else:
        pair = (baseline.shot(lambda: walls.solve(chart, support, frames, eyes, backgrounds))
                if backgrounds else dict(reason="no_reference", ms=0.))
        lid = baseline.shot(lambda: top.solve(chart, frames, eyes))
        earlier = baseline.combine(pair, lid)
        direct = baseline.shot(lambda: facets.solve(chart, frames, eyes))
        lid_only = baseline.combine(dict(reason="no_reference"), lid)
        unassisted = select(lid_only, direct)
        adjusted = baseline.shot(lambda: refine(chart, frames, eyes, earlier))
        plain = select(earlier, direct)
        selected = select(earlier, direct, adjusted)
    total = (time.perf_counter()-start)*1000.
    return dict(floor=support, walls=pair, top=lid, facets=direct,
                adjusted=adjusted, previous=earlier, unassisted=unassisted,
                conservative=plain, combined=selected, ms=total)
