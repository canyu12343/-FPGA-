"""Common descent for two optical views, two time halves and the old fit.

The candidate is useful only if each witness is better on its own. In
particular, a good fit to a bright rim cannot pay for worse disparity.
When the objective gradients conflict, the fitted anchor stays put.
"""
from dataclasses import dataclass
from itertools import combinations

import numpy as np

from geometry_v11 import measure
from geometry_v11.joint import current, lines
from geometry_v11.optics import projective as pg
from geometry_v11.panels import need
from geometry_v11.quality import slabs, solid_evidence, visibility
from geometry_v11.v19 import acquire, discover_compact, metric_fit, metric_lines, refine


def _minimum(gram):
    """Nearest point of a tiny convex hull to zero, in barycentric form.

    A minimizer on a face has constant inner product with all of its
    vertices, and a larger or equal inner product with every other vertex.
    An affinely dependent face admits a smaller independent support. The
    search therefore never needs to regularize a singular Gram matrix.
    """
    n = len(gram)
    need(1 <= n <= 6, "unsupported_gradient_count")
    for size in range(n, 0, -1):
        rhs = np.zeros(size+1)
        rhs[-1] = 1.
        for active in combinations(range(n), size):
            p = np.asarray(active)
            augmented = np.ones((size+1, size+1))
            augmented[:size, :size] = gram[np.ix_(p, p)]
            augmented[-1, -1] = 0.
            try:
                coef = np.linalg.solve(augmented, rhs)[:size]
            except np.linalg.LinAlgError:
                continue
            if not np.isfinite(coef).all() or coef.min() < -1.e-8:
                continue
            clipped = np.maximum(coef, 0.)
            if clipped.sum() <= 0.:
                continue
            w = np.zeros(n)
            w[p] = clipped/clipped.sum()
            bound = gram@w
            if np.min(bound) >= w@bound-1.e-8:
                return w
    raise ValueError("undefined_common_ray")


def direction(normal, gradient, scale):
    """Normalized steepest simultaneous reduction in a local metric."""
    h = normal.sum(axis=0)+np.diag(scale**-2)
    adjoint = np.linalg.solve(h, gradient.T).T
    lengths = np.sqrt(np.maximum(0., (gradient*adjoint).sum(1)))
    need(np.min(lengths) > 1.e-8, "stationary_witness")
    # Normalize each sensor separately. A sensor with many pixels should
    # not be able to outvote a small wall whose evidence has the other sign.
    adjoint /= lengths[:, None]
    gram = gradient@adjoint.T/lengths[:, None]
    mixture = _minimum((gram+gram.T)*.5)
    ray = -mixture@adjoint
    gain = -gradient@ray
    need(np.min(gain/lengths) > 1.e-7, "incompatible_witnesses")
    curvature = np.sum((normal@ray)*ray, axis=1)
    need(np.all(curvature > 0.), "unstable_curvature")
    # Do not move beyond the shortest individual linearized minimum.
    size = min(float(np.min(gain/curvature)), 1./np.linalg.norm(ray/scale))
    return ray*size, mixture


def _loss(error, jac, weight, cap):
    mag = np.hypot(1., error/cap)
    objective = float(weight**2@(mag-1.)*cap**2)
    w = jac.T*(weight**2/mag)
    return objective, w@jac, w@error


@dataclass
class Witnesses:
    chart: object
    edges: object
    cloud: tuple
    original: object
    height: bool
    rigid_up: bool

    def basis(self, pose):
        if self.rigid_up:
            free = metric_fit.basis(pose, self.height)
            scale = [1., 1., .12, .015]
        else:
            free = np.eye(9)
            if not self.height:
                free[6, 2] = pose.side[0]/pose.cam["baseline_mm"]
                free = np.delete(free, 6, axis=1)
            scale = [1., 1., .12, .008, .008, .008]
        return free, np.array(scale+[1.5]*(free.shape[1]-len(scale)))

    def linearize(self, pose):
        p, g, dn = pose.differential()
        uv, du = pg.optical(pose.cam, p, g)
        free, scale = self.basis(pose)
        e, j = pg.strokes(self.edges, uv, du)
        parts = [_loss(a, b@free, 1./self.edges.spread, .62) for a, b in zip(e, j, strict=True)]
        for data in self.cloud:
            r, d = pg.native(pose, data, p, g, dn)
            parts.append(_loss(r, d@free, data.inverse_sigma, .12))
        # Gravity and contact are measured once. Retain the original
        # optical and Q6 objective separately instead of counting either
        # as additional independently sampled pixels.
        value, h, rhs = self.original.terms(pose, self.chart, free)
        r, d = pg.ground(self.chart, pose, p, g, dn)
        tilt, angular, delta = _loss(r[:3], d[:3]@free, np.ones(3), 2.)
        parts.append((value.sum()+tilt, h+angular, rhs+delta))
        return (*tuple(map(np.asarray, zip(*parts))), free, scale)

    def fit(self, pose):
        cost, h, rhs, free, scale = self.linearize(pose)
        before = cost
        steps = []
        for _ in range(4):
            try:
                step, mix = direction(h, rhs, scale)
            except measure.NUMERIC:
                if steps:
                    break
                raise
            if np.linalg.norm(step/scale) < 1.e-4:
                break
            for j in range(4):
                candidate = pose.step(free@step)
                observed = self.linearize(candidate)
                if np.all(observed[0] < cost):
                    break
                step *= .5
            else:
                break
            steps.append(mix.tolist())
            pose = candidate
            cost, h, rhs, free, scale = observed
        need(steps, "no_measurable_step")
        need(np.all(before > cost), "witness_regression")
        return pose, dict(gain=(before-cost).tolist(), mixtures=steps,
                          observed_height=self.height, fixed_orientation=self.rigid_up)


def construct(study, system):
    need(len(study.strokes) >= 4, "insufficient_parallel_edges")
    pairs = {s.ends for s in study.strokes}
    rails = {(a, b) for a, b in pairs if a ^ b == 1}
    need(len(rails) >= 2, "few_uprights")
    groups = tuple(study.cloud.subset(i) for i in (1, 2))
    counts = np.min(np.asarray([data.counts for data in groups]), axis=0)
    need(np.count_nonzero(counts >= 4) >= 2, "weak_secondary_plane")
    heights = {(r["axis"], r["half"]) for r in study.heights if r["median_px"] <= .28}
    height = any({(k, 1), (k, 2)} <= heights for k in (1, 2))
    # Without three independent faces, roll and pitch are much more weakly
    # observable than yaw. Preserve the accepted up direction in that case.
    fixed = min(counts) < 8 or not height
    anchor = metric_fit.Fold(refine._Edges(system.groups), system.data, .18)
    return Witnesses(study.chart, metric_lines.subset(study.strokes), groups, anchor, height, fixed)


def attempt(state, baseline, frames, audit):
    """An inconclusive fit retains the baseline. A failed recheck refuses."""
    previous = baseline.proposal
    ev, chart = state.evidence, state.chart
    review = previous.get("review", {})
    try:
        need(state.trace.get("floor_observed") is True, "unobserved_floor")
        need(review.get("applied"), "seed_not_refined")
        pose = pg.Pose.read(previous["corners"], chart.cam)
        study = metric_fit.analyse(ev, chart, pose)
        system = slabs.preparation(chart, ev.eyes, *ev.observed, state.proposal, photometry=False)
        views = construct(study, system)
        result, details = views.fit(pose)
        audit.update(details)
        need(np.array_equal(lines.facing(pose.points(), chart.cam),
                            lines.facing(result.points(), chart.cam)), "visibility_changed")
        if not views.height:
            need(abs(result.side[0]-pose.side[0]) < 1.e-6, "unobserved_height_drift")
        proposal, _ = refine._admit(system, result, previous, review["checks"])
        audit["change_mm"] = (result.side-pose.side).tolist()
    except measure.NUMERIC as exc:
        audit.update(reason=str(exc)[:72], applied=False)
        return previous
    if state.zones is not None:
        state.zones.disjoint(proposal)
    engine = current.Refit(chart, ev.eyes, *ev.observed, proposal)
    visibility.check(frames, chart.cam, proposal)
    solid_evidence.check(proposal, chart.cam, ev.eyes, ev.observed, refit=engine)
    if "half_check" in state.trace:
        acquire.half_check(audit, ev, engine, review=True)
        if state.trace.get("source") == "measured_compact":
            audit["review_held"] = discover_compact.recheck(proposal, chart, ev, frames)
    audit["applied"] = True
    return dict(proposal, tested_only=True, released=False)
