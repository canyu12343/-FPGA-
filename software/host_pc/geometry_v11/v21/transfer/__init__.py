"""Development hypotheses for directional transfer, never a measurement licence.

Use the same print triangles, native Q6 tiles, pose Jacobians and evidence caps
as V20. A face can have a coherent disparity bias without losing all absolute
range information. Only the information matrix moves between placements.
"""
from dataclasses import dataclass

import numpy as np

from ... import measure
from ...joint import bundle, lines
from ...optics import projective
from ...panels import need
from ...v20 import face_information
from ...v20.floor_single.geometry import Contact
from ...v20.registration import gram, leverage
from ...v20.triad import triangles
from ..support_fit.kinematic import Pose

METHODS = ('common', 'panel')
ARMS = (*METHODS, 'ray', 'contact')


def whitening(rows, weights, groups, variances):
    """Apply (I + W A T A' W)^(-1/2) W to linearized image residuals.

    A maps one offset per group to the affected samples. Supports exactly
    zero offset variance. No n-by-n matrix is constructed.
    """
    w = np.asarray(weights, float)
    a = np.asarray(groups)
    j = np.asarray(rows, float)
    need(w.ndim == a.ndim == 1 and a.shape == w.shape and j.ndim == 2 and
         len(w) == len(j) > 0 and np.isfinite(j).all() and np.isfinite(w).all()
         and np.all(w > 0.) and np.issubdtype(a.dtype, np.integer) and
         set(np.unique(a)) == set(variances), 'invalid_tiles')
    data = j * w[:, None]
    for k, variance in variances.items():
        need(np.isfinite(variance) and variance >= 0., 'invalid_variance')
        ix = a == k
        mass = w[ix] @ w[ix]
        direction = w[ix] / np.sqrt(mass)
        loss = 1. - 1. / np.sqrt(1. + variance * mass)
        data[ix] -= loss * direction[:, None] * (direction @ data[ix])
    return data


def offsets(residuals, w, group):
    """Nonnegative moment estimate of the coherent variance, in squared px.

    The second moment of a group mean includes sampling error 1/sum(w²).
    Estimate *excess* energy only. This is a working covariance measured
    in the fit, not a calibration or an independent confidence interval.
    """
    r, w, g = np.asarray(residuals, float), np.asarray(w, float), np.asarray(group)
    need(r.ndim == 1 and r.shape == w.shape == g.shape and len(r) and
         np.isfinite(r).all() and np.isfinite(w).all() and np.all(w > 0.),
         'invalid_residuals')
    out = {}
    for k in np.unique(g):
        ix = g == k
        ww = w[ix] ** 2
        mean = ww @ r[ix] / ww.sum()
        out[int(k)] = float(max(0., mean ** 2 - 1. / ww.sum()))
    return out


@dataclass(frozen=True)
class View:
    common: leverage.Observation
    panel: leverage.Observation
    residual_px: tuple

    @classmethod
    def build(cls, model, cam, q, valid):
        ref = leverage.Observation.read(model, cam)
        pose = projective.Pose.read(model['corners'], cam)
        vertices = pose.points()
        order = [1, 2, 0] if pose.side[1] >= pose.side[2] else [2, 1, 0]
        tiles = bundle.quantized_observations(cam, vertices, q, valid)
        axes = tiles.ray[:, 3].astype(int)
        w = tiles.inverse_sigma
        residuals, _ = projective.native(pose, tiles, *pose.differential())
        depth = face_information.depth_jacobian(pose, tiles, order)
        visible = np.unique([ab[:2] for ab in lines.visible(vertices, cam)])
        edges = leverage.physical_jacobian(pose, order)[:, visible].reshape(-1, 9)
        obs, sizes = [], []
        for g in (np.zeros_like(axes), axes):
            variance = offsets(residuals, w, g)
            reduced = whitening(depth, w, g, variance)
            p = leverage.precision(np.concatenate((edges, reduced)))
            need(np.isfinite(p).all(), 'singular_view')
            obs.append(leverage.Observation(ref.spans, p))
            sizes.append(tuple(np.sqrt(v) for v in variance.values()))
        return cls(*obs, tuple(sizes))


def combine(uid, graph, views, model, cam, method):
    """All peers must share a direct three-way link. No connected components."""
    need(method in METHODS and uid in graph and uid not in graph[uid], 'invalid_request')
    cycles = triangles(uid, graph)
    need(cycles, 'no_direct_cycle')
    keys = [uid, *sorted({peer for pair in cycles for peer in pair})]
    need(all(k in views for k in keys), 'missing_input')
    obs = [getattr(views[k], method) for k in keys]
    need(np.allclose(obs[0].spans, model['dims'], rtol=0, atol=1e-6), 'changed_anchor')
    dims = leverage.solve(obs, 'novelty')
    proposal, shift = gram.support(model, dims, cam)
    return Pose.from_vertices(proposal['corners']), float(shift)


def place(model, shape, cam, n, h, mode):
    """Two fixed-size controls. Preserve the original range, or honor measured contact.

    A change in inferred thickness moves the hidden face, and thus the center.
    The ray control keeps the original binocular center to isolate this effect.
    The contact proposal keeps the observed bearing but re-estimates range.
    """
    need(mode in ('ray', 'contact'), 'unknown_pose')
    original = np.asarray(model['corners'], float)
    center = original.mean(0)
    g = Contact.build(cam, n, h, shape.model(cam))
    if mode == 'contact':
        direction = center - g.middle
        foot = center - .5 * shape.spans[0] * shape.axes[0]
        need(direction @ g.n < 0., 'grazing_ray')
        center = center - direction * ((foot @ g.n + g.h) / (direction @ g.n))
    out = Pose(center, shape.axes, shape.spans)
    x = out.xyz
    if mode == 'contact':
        need(np.max(np.abs(x[::2] @ g.n + g.h)) <= 2. * g.sigma, 'poor_support')
    need(x[:, 2].min() > 0. and
         np.array_equal(lines.facing(x, cam), lines.facing(original, cam)), 'facing_changed')
    dq = cam['fx'] * cam['baseline_mm'] * (1. / x[:, 2] - 1. / original[:, 2])
    need(np.max(np.abs(dq)) <= .75, 'range_step')
    shift = lines.projection(x, cam) - lines.projection(original, cam)
    need(np.linalg.norm(shift, axis=2).max() <= gram.MAX_MOVE_PX, 'projection_step')
    return out


def variants(uid, graph, views, model, cam, n, h):
    proposals = dict.fromkeys(ARMS)
    stats = {}
    for kind in METHODS:
        try:
            candidate, shift = combine(uid, graph, views, model, cam, kind)
            proposals[kind] = candidate
            stats[kind] = shift
        except measure.NUMERIC as err:
            stats[kind] = str(err)[:60]
    # Keep the two placement tests paired to exactly the same shape hypothesis.
    if proposals['panel'] is not None:
        for kind in ('ray', 'contact'):
            try:
                proposals[kind] = place(model, proposals['panel'], cam, n, h, kind)
            except measure.NUMERIC as err:
                stats[kind] = str(err)[:60]
    return proposals, stats
