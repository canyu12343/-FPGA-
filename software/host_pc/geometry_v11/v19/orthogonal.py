"""Orthogonal cuboid refit, using *observations*, not an inventory of box sizes.

Each physical edge supplies a shared normal offset/slope observation and a
differential stereo observation. Edge support is correlated along a fold, and
between the two eyes. Summing all sample weights as independent measurements
makes a printed stripe more convincing than the entire opposite end of a box.
Metric scale is anchored by supported Q6 tiles and the independently fitted
ground. Rotation, depth and angular dimensions are separate state variables.
"""
import numpy as np
from .. import measure
from ..panels import need
from ..joint import lines, bundle
from ..optics import projective as pg
from ..quality import silhouette


def split_groups(edges):
    """Give each physical edge a bounded precision, separate normal and tilt."""
    code = edges.edges @ [8, 1]
    ids, rev = np.unique(code, return_inverse=True)
    rev = rev.ravel()
    w = 1. / edges.spread**2
    norm = np.bincount(rev, w)
    row = np.arange(len(w))
    basis = np.zeros((2*len(ids), len(w)))
    basis[2*rev, row] = w/norm[rev]
    x = edges.target.mean(0)
    mean = basis[::2]@x
    diff = x-mean[rev]
    tangent = np.bincount(rev, (diff**2).sum(1)*w)/norm
    # Weighted principal direction is independent of sampling order. Its
    # sign is immaterial in the squared loss.
    scatter = (basis[::2] @ (diff[:, :, None]*diff[:, None, :]).reshape(-1, 4))
    direction = np.linalg.eigh(scatter.reshape(-1, 2, 2))[1][:, :, 1]
    factor = (diff*direction[rev]).sum(1)/np.sqrt(np.maximum(.01, tangent[rev]))
    basis[2*rev+1, row] = factor*w/norm[rev]
    return basis, np.repeat(np.sqrt(1./norm), 2), ids


class Observations:
    def __init__(self, chart, eyes, observed, seed, *, detectors=(lines.extract, silhouette.paired)):
        self.chart = chart
        self.pose = pg.Pose.read(seed["corners"], chart.cam)
        self.method = seed["method"]
        corners = self.pose.points()
        self.previous = lines.projection(corners, chart.cam)
        self.native = bundle.quantized_observations(chart.cam, corners, *observed)
        need(np.count_nonzero(self.native.counts) >= 2, "few_supported_planes")
        self.initial = float(np.median(abs(self.native.error(corners, chart.cam))))
        self.groups = []
        for detector in detectors:
            try:
                edges = detector(eyes, corners, chart.cam, 4.)
                self.groups.append((edges, *split_groups(edges)))
            except measure.NUMERIC:
                continue
        need(self.groups, "missing_boundaries")

    def terms(self, pose, *, free, signed=False, ground=True, correlated=True):
        cam = self.chart.cam
        p, j, da = pose.differential()
        uv, du = pg.optical(cam, p, j)
        rows = []
        for strokes, bases, sigma, _ in self.groups:
            r, a = pg.strokes(strokes, uv, du)
            if correlated:
                # Integrate over an edge before robustification. A common
                # shift is distinct from a tilt and a left/right difference.
                joined = np.concatenate([r[:, :, None], a], axis=2)
                effective = bases @ joined
                common = .5*(effective[0]+effective[1])
                difference = effective[1]-effective[0]
                spread = np.hypot(sigma, np.tile([.24, .095], len(sigma)//2))
                for value, sd in ((common, spread), (difference, np.hypot(sigma, .32))):
                    rows.append((value[:, 0], value[:, 1:], sd*np.sqrt(len(self.groups)), .55))
            else:
                rows.append((r.ravel(), a.reshape(-1, 9),
                             np.tile(strokes.spread, 2)*np.sqrt(len(self.groups)), .62))
        rq, jq = pg.native(pose, self.native, p, j, da)
        rows.append((rq, jq, 1./self.native.inverse_sigma, .18))
        if ground:
            rg, jg = pg.ground(self.chart, pose, p, j, da)
            rows.append((rg, jg, np.ones(4), 2.5))
        r, a, sd, scale = zip(*rows)
        smooth = np.concatenate([np.full(len(x), k) for x, k in zip(r, scale, strict=True)])
        return np.hstack(r), np.vstack(a)[:, free], np.hstack(sd), smooth

    def fit(self, *, turn="free", ground=True, correlated=True):
        # Step scales are physical observation units: pixels, disparity pixels,
        # then radians about camera axes and changes of angular extent in pixels.
        axes = {"none": [], "upright": [4], "free": [3, 4, 5]}[turn]
        free = [0, 1, 2, *axes, 6, 7, 8]
        sigma = np.asarray([3., 3., .28, .018, .045, .018, 3., 4., 4.])[free]
        start = pose = self.pose
        change = np.zeros(len(free))
        def normal(pose, state):
            r, a, sd, scale = self.terms(pose, free=free, ground=ground, correlated=correlated)
            root = np.hypot(1., r/scale)
            weight = a.T/(sd*sd*root)
            cost = ((scale/sd)**2 @ (root-1.) + .5*np.sum((state/sigma)**2))
            return cost, weight@a+np.diag(sigma**-2), -weight@r-state/sigma**2
        before, mat, rhs = normal(pose, change)
        cost = before
        for _ in range(7):
            delta = np.linalg.solve(mat, rhs)
            if np.linalg.norm(delta/sigma) < 2.e-4:
                break
            step = np.zeros(9)
            step[free] = delta
            candidate = pose.step(step)
            updated, left, right = normal(candidate, change+delta)
            if updated > cost:
                break
            pose, change, cost, mat, rhs = candidate, change+delta, updated, left, right
        pts = pose.points()
        shift = float(np.max(np.linalg.norm(lines.projection(pts, pose.cam)-self.previous, axis=2)))
        qerr = float(np.median(abs(self.native.error(pts, pose.cam))))
        need(shift <= 4. and np.max(abs(np.log(pose.side/start.side))) <= np.log(1.08),
             "outside_local_basin")
        need(qerr <= min(.28, self.initial+.045), "weak_depth_support")
        result = measure.geometry(pose.side[[1, 2, 0]], pts, pose.cam)
        return dict(result, method=self.method, review=dict(applied=True, checks=dict(
            tiles=self.native.counts, before=self.initial, after=qerr,
            contour_shift_px=shift, objective=[float(before), float(cost)])))
