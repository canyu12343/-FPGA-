"""Experimental geometric cross-check of one accepted stereo acquisition.

The ordinary installation is kept if the additional evidence is inconclusive.
The optional strict output is separate so that refusals stay in its denominator.
This module is not imported by the production station.
"""
from dataclasses import replace
from time import perf_counter

import numpy as np

from .. import measure
from ..joint import current
from ..optics import projective as pg
from ..panels import need
from ..quality import slabs, solid_evidence, visibility
from . import acquire, metric_fit, metric_native, refine


def _height(study):
    """Each admissible wall must agree over both eyes and both time slices."""
    selected = {}
    for row in study.heights:
        if row["cells"] >= 8 and row["median_px"] <= .28:
            selected.setdefault(row["axis"], {})[row["half"]] = row
    votes = []
    for pair in selected.values():
        if set(pair) != {1, 2}:
            continue
        votes.extend(pair[1]["height_mm"]+pair[2]["height_mm"])
    if not votes:
        return dict(status="no_complete_wall")
    pose = study.initial
    projected = np.ptp(votes)/pose.displacement()
    shift = (np.median(votes)-pose.side[0])/pose.displacement()
    if projected > 1.:
        flag = "inconsistent_endpoints"
    elif abs(shift) > 1.:
        flag = "contradicts_height"
    else:
        flag = "repeatable"
    return dict(status=flag, observations=len(votes), median_mm=float(np.median(votes)),
                spread_px=float(projected), shift_px=float(shift))


def _propose(state, previous, audit):
    ev = state.evidence
    chart = state.chart
    pose = pg.Pose.read(previous["corners"], chart.cam)
    study = metric_fit.analyse(ev, chart, pose)
    audit.update(wall_votes=study.heights, height=_height(study),
                 spans=metric_native.span_votes(study.cloud, study.strokes, pose),
                 stereo=metric_native.intersections(study.strokes, chart.cam, chart.n),
                 edges=[list(s.ends) for s in study.strokes])
    status = previous.get("review", {})
    need(status.get("applied"), "seed_not_refined")
    checks = status["checks"]
    system = slabs.preparation(chart, ev.eyes, *ev.observed, state.proposal, photometry=False)
    candidate, fit = study.fit(system=system)
    audit["fit"] = fit
    # No change when the opposing half rejects either optical support or
    # the native measurements. A large intensity score cannot buy bad depth.
    gain = np.asarray(fit["held_gain"])
    need(audit["height"]["status"] == "repeatable", audit["height"]["status"])
    need(fit["height_from_wall"], "unobserved_height")
    need(fit["split_shift_px"] <= 1. and fit["normalized_split"] <= 2.,
         "inconsistent_stereo_folds")
    need(np.min(gain[:, 0]) > 0., "held_contour")
    need(np.min(gain[:, 1]) >= 0., "held_disparity")
    need(np.min(gain.sum(1)) > 0., "held_gain")
    proposed, verified = refine._admit(system, candidate, previous, checks)
    return dict(proposed, review=dict(applied=True, path="metric", checks=verified))


def enhance(state, previous):
    """Keep the numerical proposal distinct from a release on real images."""
    audit = dict(applied=False, accuracy_verified=False)
    result = previous
    try:
        need(state.trace.get("floor_observed", False), "unobserved_floor")
        result = _propose(state, previous, audit)
        audit["applied"] = True
    except measure.NUMERIC as exc:
        audit["reason"] = str(exc)[:72]
    return result, audit


def propose(state):
    """Compatible with refine.propose. Must be followed by installation gates."""
    result, diagnostic = enhance(state, refine.propose(state))
    return dict(result, review=dict(result["review"], metric=diagnostic))


def install(state, baseline, frames, *, strict=False):
    """Validate an alternative against the unmodified burst and support."""
    # baseline is an installed acquire.reviewed(..., "refine") from state,
    # including the case where the existing checks retained the original seed.
    need(baseline.chart is state.chart and baseline.evidence is state.evidence,
         "unrelated_metric_baseline")
    trace = dict(baseline.trace)
    proposed, audit = enhance(state, baseline.proposal)
    trace["metric"] = audit
    if strict:
        need(audit.get("height", {}).get("status") == "repeatable", "unsupported_metric_height")
    if not audit["applied"]:
        return replace(baseline, trace=trace)
    ev, chart = state.evidence, state.chart
    if state.zones is not None:
        state.zones.disjoint(proposed)
    engine = current.Refit(chart, ev.eyes, *ev.observed, proposed)
    visibility.check(frames, chart.cam, proposed)
    solid_evidence.check(proposed, chart.cam, ev.eyes, ev.observed, refit=engine)
    if "half_check" in trace:
        acquire.half_check(trace, ev, engine, review=True)
        if trace.get("source") == "measured_compact":
            from . import discover_compact
            trace["review_held"] = discover_compact.recheck(proposed, chart, ev, frames)
    trace["review"] = "metric"
    return replace(baseline, proposal=proposed, engine=engine, trace=trace)


def reviewed(state, frames, *, strict=False):
    """Build and verify the baseline before considering any geometry update."""
    first = replace(state, trace=dict(state.trace))
    baseline = acquire.reviewed(first, frames, "refine")
    start = perf_counter()
    enhanced = install(state, baseline, frames, strict=strict)
    enhanced.trace["metric_ms"] = (perf_counter()-start)*1000.
    return enhanced
