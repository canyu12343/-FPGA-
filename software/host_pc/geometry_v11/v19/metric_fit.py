"""Cross-checked common-ground constrained projective cuboid fit.

Only apparent centre, stereo scale, azimuth and supported spans are free.
The sensitivity estimate has no numerical prior. It is a local conditioning
diagnostic and is never promoted to an accuracy certificate.
"""
from dataclasses import dataclass

import numpy as np

from ..joint import lines
from ..optics import projective as pg
from ..panels import need
from ..quality import slabs
from . import metric_lines, metric_native, refine


@dataclass(frozen=True)
class Fold:
    edges: object
    data: object
    scale: float = .12

    def terms(self, pose, chart, free):
        p, g, da = pose.differential()
        uv, du = pg.optical(pose.cam, p, g)
        optics, mat, rhs = self.edges.normal(uv, du, free)
        err, dd = pg.native(pose, self.data, p, g, da)
        q = dd@free
        scaled = np.hypot(1., err/self.scale)
        inv = self.data.inverse_sigma
        jtw = q.T*(inv**2/scaled)
        mat += jtw@q
        rhs += jtw@err
        distance = float((inv**2)@(scaled-1.))*self.scale**2
        # One floor observation. Express its uncertainty in mm and do
        # not count the same plane four times at the four bottom corners.
        r, h = pg.ground(chart, pose, p, g, da)
        support = .5*r[-1]**2
        b = h[-1]@free
        mat += np.outer(b, b)
        rhs += b*r[-1]
        return np.array([optics, distance, support]), mat, rhs


def basis(pose, height):
    """Six or seven orthogonal-coordinate increments of a calibrated pose."""
    cols = [*np.eye(9)[:3], np.r_[np.zeros(3), pose.axes[0], np.zeros(3)]]
    if height:
        cols.append(np.eye(9)[6])
    else:
        # Pose.step scales all three physical spans with disparity. Cancel
        # that scaling exactly for an unseen height, even at finite step.
        cols[2][6] = pose.side[0]/pose.cam["baseline_mm"]
    cols.extend(np.eye(9)[7:])
    return np.column_stack(cols)


def solve(fold, start, chart, height, *, anchor=None):
    pose = start
    free = basis(pose, height)
    params = free.shape[1]
    sigma = np.array([2., 2., .18, .03] + [3.]*(params-4))
    prior = np.diag(sigma**-2)
    delta = np.zeros(params)
    def evaluate(candidate):
        t, normal, grad = fold.terms(candidate, chart, free)
        if anchor is None:
            return t, normal, grad
        # The installation gate has a distinct likelihood with its own
        # supports. Joint optimization may use it to regularise movements,
        # never to supply an independent sample to the held-fold test.
        o, a, b = anchor.terms(candidate, chart, free)
        return t+o, normal+a, grad+b
    terms, h, rhs = evaluate(pose)
    cost = terms.sum()
    for _ in range(5):
        step = np.linalg.solve(h+prior, -rhs-prior@delta)
        if np.linalg.norm(step/sigma) < .0001:
            break
        alternative = pose.step(free@step)
        new, g, v = evaluate(alternative)
        trial = delta+step
        total = new.sum()+.5*trial@(prior@trial)
        if total > cost:
            break
        pose, delta, cost, h, rhs = alternative, trial, total, g, v
    # Report only sensitivities identifiable from observations. The movement
    # regularizer in the solver is explicitly absent from this inversion.
    need(np.linalg.matrix_rank(h) == params, "insufficient_metric_rank")
    information = np.linalg.inv(h)
    derivative = pose.displacement() * (np.eye(9)[6:] - np.outer(
        pose.side/pose.cam["baseline_mm"], np.eye(9)[2])) @ free
    variance = np.diag(derivative@information@derivative.T)
    sensitivity = np.sqrt(np.maximum(0., variance))
    return pose, [None if i == 0 and not height else float(x) for i, x in enumerate(sensitivity)]


@dataclass(frozen=True)
class Study:
    initial: object
    chart: object
    strokes: list
    cloud: object
    heights: list

    def fold(self, section):
        selected = metric_lines.subset(self.strokes, section)
        cells = self.cloud.subset(None if section is None else section+1)
        return Fold(refine._Edges([selected]), cells)

    def fit(self, *, level=True, system=None):
        pose = self.initial
        chart = self.chart
        need(len(self.strokes) >= 4, "few_joint_strokes")
        chart_axis = chart.n
        if level:
            axes = slabs.level(pose.axes, chart_axis)
            start = pg.Pose(pose.center, axes, pose.side, pose.cam)
        else:
            start = pose
        folds = [self.fold(j) for j in (0, 1)]
        counts = np.min(np.array([f.data.counts for f in folds]), 0)
        need(max(counts[1:]) >= 8, "unsupported_wall")
        paired = {tuple(s.ends) for s in self.strokes}
        # A wall on each side of a fold or a resolved roof and front are
        # needed to distinguish the two horizontal spans.
        walls = min(counts[1:]) >= 4
        roof_pair = any((i+1, j+1) in paired for i, j in paired if (i | j) & 1 == 0)
        need(walls or (counts[0] >= 4 and roof_pair), "ambiguous_thickness")
        height = (roof_pair and bool(self.heights))
        candidates, gains = [], []
        for j, train in enumerate(folds):
            test = folds[1-j]
            result, _ = solve(train, start, chart, height)
            candidates.append(result)
            free = basis(result, height)
            before = test.terms(pose, chart, free)[0]
            after = test.terms(result, chart, free)[0]
            gains.append(before-after)
        gains = np.stack(gains)
        valid = self.fold(None)
        anchor = (Fold(refine._Edges(system.groups), system.data, .18) if system is not None else None)
        candidate, sigma = solve(valid, start, chart, height, anchor=anchor)
        if anchor is not None:
            _, sigma = solve(valid, start, chart, height)
        movement = np.max(np.linalg.norm(
            lines.projection(candidates[0].points(), pose.cam)-
            lines.projection(candidates[1].points(), pose.cam), axis=2))
        sigma0 = sigma if height else sigma[1:]
        split = abs(candidates[0].side-candidates[1].side)
        disagreement = np.max((split if height else split[1:])/np.maximum(.01, sigma0))
        return candidate, dict(held_gain=gains.tolist(), spread_mm=sigma, split_shift_px=float(movement),
                               normalized_split=float(disagreement), split_mm=split.tolist(),
                               height_from_wall=height, leveled=bool(level))


def analyse(ev, chart, pose):
    strokes = metric_lines.locate(ev.eyes, pose)
    interior = metric_native.samples(ev, pose)
    heights = metric_native.height_votes(interior, strokes, pose, chart.n)
    return Study(pose, chart, strokes, interior, heights)
