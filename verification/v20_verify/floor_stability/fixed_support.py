"""Single-pass E99 experiment. Freeze membership at the measured floor quorum.

Only rays satisfying the production acceptance band at the lower-image seed
enter the dense solve. Their robust and per-tile weights remain native. Both
half estimates and the full estimate start before dense refinement. The same
raw full field and the same lower-half rectangle still challenge the result.
"""
from dataclasses import dataclass

import cv2
import numpy as np

from geometry_v11 import field_support, panels
from geometry_v11.optics import native, support
from geometry_v11.panels import need
from geometry_v11.v20.reentry import ground


@dataclass
class _Data:
    rows: np.ndarray
    x: np.ndarray
    y: np.ndarray
    tile: np.ndarray
    h: int
    w: int
    fb: float

    def predict(self, plane):
        return self.rows[:, 0]*plane[0]+self.rows[:, 1]*plane[1]+plane[2]

    def supported(self, plane):
        p = self.predict(plane)
        return (abs(self.rows[:, 2]-p) < self.rows[:, 3]) & field_support.measurable(p, self.fb)

    def coverage(self, good, full):
        n = len(np.unique(self.tile[good]))
        need(n >= 50 and np.ptp(self.x[good]) > self.w*.42
             and np.ptp(self.y[good]) > self.h*.19
             and len(np.unique(self.tile[good & (self.y > self.h*.55)])) >= 30, "partial_floor")
        if full:
            need((np.histogram(self.x[good], 6, (0, self.w))[0] >= 4).sum() >= 4,
                 "no_horizontal_span")
        return n


def _data(evidence, slot, cam):
    fb = cam["fx"]*cam["baseline_mm"]
    h, w = evidence.med.shape[1:]
    d = evidence.med[slot].astype(float)/64.-cam["d_cx"]
    y, x = np.nonzero(evidence.pairs[slot] & field_support.measurable(d, fb))
    need(len(x) >= 120, "too_few_floor_returns")
    z = d[y, x]
    band = np.clip(.013*z, .12, .50)
    tile = (y//12)*((w+11)//12)+x//12
    region = .65+.6*(y > h*.55)+.2*(abs(x-cam["cx"]) > w*.33)
    rows = np.column_stack(((x-cam["cx"])/cam["fx"], (y-cam["cy"])/cam["fy"],
                            z, band, tile, region))
    return _Data(rows, x, y, tile, h, w, fb)


def _refine(rows, seed, rounds):
    plane = seed
    for i in range(1, rounds+1):
        gram, rhs = native.equations(rows, plane)
        need(np.linalg.cond(gram) < 1.e5, "floor_ill_conditioned")
        proposal = np.linalg.solve(gram, rhs)
        change = float(np.linalg.norm(proposal-plane))
        plane = proposal
        if change < 1.e-4:
            break
    return plane, i, change


def _corners(evidence, cam):
    h, w = evidence.med.shape[1:]
    return panels.rays(np.array([[a, b] for a in (0., w-1.) for b in (h*.5, h-1.)]), cam)


def _sigma(d, plane, mask):
    e = (d.rows[:, 2]-d.predict(plane))[mask]
    return max(1./64., 1.4826*float(np.median(abs(e-np.median(e)))))


def _gaps(d, good):
    """Distance outside the convex hull of actual native supporting rays."""
    points = np.column_stack((d.x[good], d.y[good])).astype("i4")
    hull = cv2.convexHull(points)
    return [max(0., -cv2.pointPolygonTest(hull, (x, y), True))
            for x in (0., d.w-1.) for y in (d.h*.5, d.h-1.)]


def _solve(evidence, cam, motion, provider, log):
    need(0. <= motion <= 1., "moved_surface")
    corners = _corners(evidence, cam)
    # No half sees its peer's mask, samples, or plane.
    starts, halves = [], []
    for slot in (1, 2, 0):
        if slot:
            seed = support.seed(evidence, slot, cam, numeric=provider)
            starts.append(seed)
        else:
            seed = (starts[0]+starts[1])*.5
        d = _data(evidence, slot, cam)
        core = d.supported(seed)
        need(core.sum() >= 120, "too_few_floor_returns")
        plane, steps, change = _refine(d.rows[core], seed, 32)
        if log is not None:
            prefix = f"slot{slot}_"
            log[prefix+"rays"] = len(d.x)
            log[prefix+"fixed"] = int(core.sum())
            log[prefix+"upper_fixed"] = int((core & (d.y < d.h*.5)).sum())
            log[prefix+"steps"] = steps
            log[prefix+"last_change"] = change
            log[prefix+"seed_shift_px"] = float(np.max(abs(corners@(plane-seed))))
        need(change < 1.e-4, "floor_not_converged")
        norm = np.linalg.norm(plane)
        need(plane[1] > .45*norm and plane[2] > .04*norm and abs(plane[0]) < .45*norm
             and d.fb/4500. < norm < d.fb/60., "wall_or_ceiling")
        good = d.supported(plane)
        cells = d.coverage(good, not slot)
        # Newly agreeing pixels cannot rescue a disappearing original footprint.
        d.coverage(good & core, not slot)
        if log is not None:
            log[prefix+"max_hull_gap_px"] = max(_gaps(d, good & core))
        if slot:
            halves.append(plane)

    u, v, z, _ = provider.sample(evidence, 0, cam)
    prediction = panels.rays(np.column_stack((u, v)), cam)@plane
    eligible = field_support.measurable(prediction, d.fb)
    supported = eligible & (abs(z-prediction) < np.clip(.013*z, .12, .50))
    need(supported.sum() >= max(50, eligible.sum()*.12), "weak_floor_consensus")
    sigma = _sigma(d, plane, good)
    error = [float(np.max(abs(corners@(p-plane)))) for p in halves]
    limit = max(.50, 3.*sigma)
    if log is not None:
        log.update(max_error_px=max(error), limit_px=limit,
                   half_gap_px=float(np.max(abs(corners@((halves[0]-halves[1])*.5)))),
                   center_drift_px=float(np.max(abs(corners@(plane-(halves[0]+halves[1])*.5)))),
                   cells=cells, sigma_px=sigma)
    need(max(error) <= limit, "inconsistent_floor")
    stats = dict(height_mm=float(d.fb/norm), down_deg=float(np.rad2deg(np.arcsin(plane[2]/norm))),
                 normal=(-plane/norm).tolist(), cells=cells, sigma_px=sigma,
                 split_error_px=error, motion=float(motion))
    return native.Chart((stats["normal"], stats["height_mm"]), cam), stats


def fit(evidence, cam, motion, *, numeric=None, log=None):
    """Drop-in replacement for local.ground.fit with optional scalar diagnostics."""
    if log is not None:
        log.clear()
    try:
        result = _solve(evidence, cam, motion, ground if numeric is None else numeric, log)
    except ValueError as exc:
        if log is not None:
            log["reason"] = str(exc)[:64]
        raise
    if log is not None:
        log["reason"] = "ok"
    return result


def explain(evidence, cam, *, numeric=None):
    """Post-hoc decomposition for an original solve reaching the split check.

    Continue EACH original half for the same additional iteration budget as
    the full solve. Then use the common starting point with the same half
    data to isolate the effect of changing the mask and order statistics.
    Diagnostic counterfactuals never enter either solver.
    """
    provider = ground if numeric is None else numeric
    rays = _corners(evidence, cam)
    first, continued, common = [], [], []
    log = {}
    for i in (1, 2):
        p, _ = support.dense(evidence, i, cam, numeric=provider)
        first.append(p)
    seed = (first[0]+first[1])*.5
    for i, p in enumerate(first, 1):
        d = _data(evidence, i, cam)
        later, _, change = _refine(d.rows, p, 8)
        continued.append(later)
        common.append(_refine(d.rows, seed, 8)[0])
        log[f"self{i}_px"] = float(np.max(abs(rays@(later-p))))
        log[f"self{i}_last"] = change
        log[f"half{i}_max_hull_gap_px"] = max(_gaps(d, d.supported(p)))
    d = _data(evidence, 0, cam)
    plane, steps, change = _refine(d.rows, seed, 8)
    center = (continued[0]+continued[1])*.5
    common_center = (common[0]+common[1])*.5
    gap = rays@((first[0]-first[1])*.5)
    drift = rays@(plane-seed)
    index = int(np.argmax(abs(gap)+abs(drift)))
    good = d.supported(plane)
    need(good.any(), "partial_floor")
    tolerance = max(.50, 3.*_sigma(d, plane, good))
    paired = evidence.pairs[1, d.y, d.x] & evidence.pairs[2, d.y, d.x]
    joint = good & paired
    if joint.any():
        s = evidence.med[:, d.y[joint], d.x[joint]].astype(float)
        contrast = s[0]-(s[1]+s[2])*.5
        log["paired_code_shift_px"] = float(contrast.mean()/64.)
        log["paired_code_abs_shift_px"] = float(abs(contrast).mean()/64.)
    log.update(worst_corner=index, half_gap_px=float(gap[index]), drift_px=float(drift[index]),
               self_px=float(rays[index]@(center-seed)),
               start_px=float(rays[index]@(common_center-center)),
               population_px=float(rays[index]@(plane-common_center)),
               max_error_px=float(abs(gap[index])+abs(drift[index])), limit_px=tolerance,
               worst_hull_gap_px=_gaps(d, good)[index],
               promoted=int((good & ~d.supported(seed)).sum()), inliers=int(good.sum()),
               unpaired=int((good & ~paired).sum()), full_steps=steps, full_last=change)
    return log
