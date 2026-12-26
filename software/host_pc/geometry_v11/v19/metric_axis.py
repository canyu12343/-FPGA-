"""Optional one-span cross-check after the ordinary installation gates.

An unresolved wall cannot supply a velocity, height, or angular scale. Use
two independent time slices and both camera endpoints. Keep the observed
surface fixed and move at most its opposing boundary. Other spans cannot
compensate for an unsupported correction.
"""
from dataclasses import replace

import numpy as np

from .. import measure
from ..joint import current, lines
from ..optics import projective as pg
from ..panels import need
from ..quality import slabs, solid_evidence, visibility
from . import acquire, metric_fit, metric_native, refine


def corroborate(study):
    """A resolution proxy uses no reference dimension or target tolerance."""
    pose = study.initial
    votes = metric_native.span_votes(study.cloud, study.strokes, pose)
    walls = {(v["axis"], v["half"]): v for v in study.heights}
    inventory = {}
    for reading in votes:
        axis = reading["axis"]
        half, face = reading["half"], reading["face"]
        if reading["median_px"] > .28:
            continue
        if axis == 0:
            # Use the bottom line and external vertical direction to remove
            # the current orientation from the front-height estimate.
            height = walls.get((face, half))
            if height is None or height["median_px"] > .28:
                continue
            reading = dict(reading, mm=height["height_mm"])
        inventory.setdefault((axis, face), {})[half] = reading
    spans, disputed = {}, set()
    for (axis, face), pair in inventory.items():
        if set(pair) != {1, 2}:
            continue
        mm = np.array([pair[h]["mm"] for h in (1, 2)])
        optical = np.array([pair[h]["optical_mm"] for h in (1, 2)])
        # Keep plane-correlated disparity error. The same two pixel arrays
        # are sampled at both times, so the line uncertainty is never divided
        # by the number of cross checks.
        n = min(42., min(pair[h]["cells"] for h in (1, 2)))
        noise = max(pair[h]["median_px"] for h in (1, 2))/np.sqrt(n)
        disparity = pose.cam["fx"]*pose.cam["baseline_mm"]/pose.center[2]
        sigma = np.hypot(optical.max(), np.hypot(noise, 1./64.)*pose.side[axis]/disparity)
        if np.ptp(mm) > 3.*sigma:
            disputed.add(axis)
            continue
        spans.setdefault(axis, []).append((np.median(mm), sigma, mm, face))
    summary = []
    for axis, group in spans.items():
        best = min(group, key=lambda r: r[1])
        size, sigma, _, face = best
        result = np.concatenate([v[2].ravel() for v in group])
        conflict = any(abs(s-size) > 3.*np.hypot(sigma, t) for s, t, _, _ in group)
        delta = result-pose.side[axis]
        repeat = (axis not in disputed and not conflict)
        summary.append(dict(axis=axis, face=face, change=float(size-pose.side[axis]),
                            resolution=float(sigma), spread=float(np.ptp(result)), repeat=repeat,
                            resolved=bool(repeat and (delta.min() > sigma or delta.max() < -sigma))))
    return summary


def constrained_direction(pose, system, axis):
    """Return the derivative of the negative and positive planes per mm."""
    weights = np.zeros(6)
    if system.data.counts[axis] > 0:
        # A supported visible face is stationary.
        if system.data.index[axis] == 0:
            weights[axis+3] = 1.
        else:
            weights[axis] = -1.
    elif axis == 0:
        # Neither roof nor base has direct support. The independent floor
        # supplies only the bottom, so no step may move that bottom.
        weights[axis+3] = 1.
    else:
        weights[axis] = -.5
        weights[axis+3] = .5
    return weights


def moved(pose, axis, direction, step):
    size = pose.side.copy()
    size[axis] += step
    need(size.min() > 1., "vanished_span")
    translation = .5*step*(direction[axis]+direction[axis+3])
    return pg.Pose(pose.center+translation*pose.axes[axis], pose.axes, size, pose.cam)


def update(state, installed, audit):
    """Numerical stage. Call install for current-frame and solid checks."""
    ev, chart = state.evidence, state.chart
    prev = installed.proposal
    need(state.trace.get("floor_observed") is True, "unobserved_floor")
    pose = pg.Pose.read(prev["corners"], chart.cam)
    study = metric_fit.analyse(ev, chart, pose)
    summary = corroborate(study)
    audit["spans"] = summary
    supported = [row for row in summary if row["resolved"]]
    need(prev.get("review", {}).get("applied"), "unreviewed_seed")
    need(supported, "no_resolved_shift")
    system = slabs.preparation(chart, ev.eyes, *ev.observed, state.proposal, photometry=False)
    # The old objective is an independent direction check. Do not add it
    # to the new observations as if it were another physical sensor.
    residual, jac, inv, sigma = system.jac(pose, 1., 0.)
    information = inv**2/np.hypot(1., residual/sigma)
    options = []
    for row in supported:
        axis = row["axis"]
        tangent = constrained_direction(pose, system, axis)
        derivative = (jac@tangent)/system.scale
        curvature = information@(derivative*derivative)
        if curvature <= 0.:
            continue
        newton = -(information*derivative)@residual/curvature
        if newton*row["change"] <= 0.:
            continue
        step = np.sign(newton)*min(abs(newton), abs(row["change"]))
        row["sided_update_mm"] = float(step)
        if abs(step) < row["resolution"]:
            continue
        corrected = moved(pose, axis, tangent, step)
        if axis == 0 and tangent[0] != 0.:
            old = pose.points()[::2].mean(0)@chart.n+chart.h
            new = corrected.points()[::2].mean(0)@chart.n+chart.h
            if abs(new) > abs(old):
                continue
        score = abs(step)/row["resolution"]
        options.append((score, axis, corrected, step))
    need(options, "unsupported_direction")
    _, axis, result, step = max(options, key=lambda pair: pair[0])
    need(np.array_equal(lines.facing(pose.points(), chart.cam),
                        lines.facing(result.points(), chart.cam)), "visibility_changed")
    checks = prev["review"]["checks"]
    proposal, updated = refine._admit(system, result, prev, checks)
    audit.update(axis=axis, step_mm=float(step))
    return dict(proposal, review=dict(applied=True, checks=updated, path="verified_span"))


def install(state, installed, frames):
    """Return a complete Initial or propagate the standard installation veto."""
    need(state.chart is installed.chart and state.evidence is installed.evidence,
         "unrelated_metric_baseline")
    audit = dict(applied=False, accuracy_verified=False)
    trace = dict(installed.trace, metric_axis=audit)
    try:
        proposed = update(state, installed, audit)
    except measure.NUMERIC as exc:
        audit["reason"] = str(exc)[:72]
        return replace(installed, trace=trace)
    chart, ev = state.chart, state.evidence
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
    trace["review"] = "verified_span"
    audit["applied"] = True
    return replace(installed, proposal=proposed, engine=engine, trace=trace)
