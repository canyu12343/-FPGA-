"""Diagnostic only. Test all Q6 regions before deciding target ambiguity.

No scene centre, foreground size, known distance or previous object chooses
the ROI. A second geometrically admissible region blocks any recommendation.
No accepted observation retains object dimensions or enters another group.
"""
from collections import Counter

import cv2
import numpy as np
from dataclasses import replace

from geometry_v11 import burst, field_corner, measure
from geometry_v11.optics import native, support
from geometry_v11.panels import need
import metric_pivot


def connected(frames, cam):
    motion = burst.check([(f["raw_left"].copy(), f["raw_right"].copy()) for f in frames])
    need(motion <= 1., "moved_surface")
    ev = native.Evidence(frames)
    chart, _ = support.fit(ev, cam, motion)
    q, stable = ev.observed
    row, col = np.nonzero(stable & (q > 0) & (q < 6144))
    x, y, d = chart.chart(np.c_[col, row], q[row, col]/64.)
    gap = d*chart.h/chart.B
    rise = gap-y
    elevated = (rise > 7.) & (rise < 1.5*gap) & (d > 4.3)
    mask = np.zeros(q.shape, "u1")
    mask[row[elevated], col[elevated]] = 1
    _, tags, stats, _ = cv2.connectedComponentsWithStats(cv2.dilate(mask, np.ones((3,3),"u1")))
    chosen = np.flatnonzero((stats[1:, 2] >= 8) & (stats[1:, 3] >= 8) &
                            (stats[1:, 4] >= 64))+1
    keys = tags[row, col]
    for index in chosen:
        keep = elevated & (keys == index)
        yield metric_pivot.Front(chart, *(arr[keep] for arr in (x, y, d, rise, col, row)))


def align(front):
    """Gravity-preserving rotation measured from the unfiltered Q6 interior.

    In a gravity-aligned frame, a vertical plane has a disparity that is
    affine in horizontal position. Rotate both the chart and the measured
    coordinates by the same yaw. The new chart still samples the original
    pixel arrays. No resampled disparity or plane-filled hole is created.
    """
    mask = front.center()
    x, q = front.x[mask], front.d[mask]
    tile = (front.row[mask]//11)*640+front.col[mask]//11
    need(np.ptp(x) > 4., "short_plane")
    c = front.chart
    p = np.stack([np.ones(len(x)), x/c.F], axis=-1)
    _, key, count = np.unique(tile, return_inverse=True, return_counts=True)
    need(count.size >= 4, "insufficient_regions")
    weight = 1./np.sqrt(count[key])
    for _ in range(5):
        coefficients, _, rank, _ = np.linalg.lstsq(p*weight[:,None], q*weight, rcond=None)
        need(rank == 2, "underdetermined_plane")
        residual = q-p@coefficients
        sigma = max(1./64., 1.4826*float(np.median(abs(residual-np.median(residual)))))
        weight = 1./np.sqrt(count[key]*np.hypot(1., residual/sigma))
    magnitude = np.linalg.norm(coefficients)
    need(magnitude > 0. and coefficients[0] > 0., "unobserved_surface")
    cos, sin = coefficients/magnitude
    chart = field_corner.Chart((c.n, c.h), c.cam)
    chart.u = c.u*cos-c.t*sin
    chart.t = c.t*cos+c.u*sin
    divisor = cos+sin*front.x/c.F
    need(np.min(divisor) > .1, "near_horizon_singularity")
    return replace(front, chart=chart, x=(cos*front.x-sin*c.F)/divisor,
                   y=front.y/divisor, d=front.d/divisor, rise=front.rise/divisor)


def diagnose(regions, frames, data, identity, *, method):
    need(method in ("pivot", "yaw", "panel"), "unknown_protocol")
    veto = Counter()
    admitted = 0
    try:
        for front in regions:
            try:
                need(len(front.x) >= 64, "sparse_observable_patch")
                if method == "panel":
                    metric_pivot.previous(front, frames, identity)
                else:
                    if method == "yaw":
                        front = align(front)
                    center = front.center()
                    metric_pivot.explicit(front, data, center, front.extent())
                    metric_pivot.take(front, frames, identity, {})
            except measure.NUMERIC as exc:
                veto[str(exc)[:64]] += 1
            else:
                admitted += 1
        need(admitted > 0, "no_verified_front")
        need(admitted == 1, "multiple_verified_fronts")
        reason = "one_verified_front"
    except measure.NUMERIC as exc:
        reason = str(exc)[:64]
    need(sum(veto.values())+admitted == len(regions), "unaccounted_component")
    return dict(regions=len(regions), veto=dict(veto), eligible=admitted, reason=reason)


def compare(frames, cam, identity):
    # The three alternatives see exactly the same regions in every frame.
    # For a method with a mandatory terminal exposure, try that veto first.
    methods = ("pivot", "yaw", "panel")
    data = measure.planes(frames[-1])
    try:
        regions = list(connected(frames, cam))
    except measure.NUMERIC as exc:
        return {m: dict(regions=0, veto={}, eligible=0, reason=str(exc)[:64]) for m in methods}
    return {m: diagnose(regions, frames, data, identity, method=m) for m in methods}
