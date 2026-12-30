"""Differential Q4 grid compensation on the exact same line and depth evidence.

Only image coordinates in the residual are adjusted. Surface labels, regional
sampling, weights, uncertainty and the floor estimate are all frozen. In
particular projection and the hardware packet stay in their original domains.
"""
from dataclasses import replace
import numpy as np
from geometry_v11 import measure
from geometry_v11.panels import need
from geometry_v11.quality.bundle_views import Snapshot


def sample(grid, u, v, eye):
    dx, dy, valid = grid(u, v, eye)
    delta = np.stack((dx, dy), axis=-1)
    need(np.all(valid) and np.isfinite(delta).all(), "outside_registered_grid")
    return delta


def offsets(packet, grid):
    cam, obs = packet.chart.cam, packet.samples
    focal = np.array([cam["fx"], cam["fy"]], float)
    need(np.all(focal > 0) and len(obs.code) and np.all(obs.ray[:, 2] == 1),
         "unusable_sample")
    uv = obs.ray[:, :2]*focal + [cam["cx"], cam["cy"]]
    # Interior samples are actual median-residual pixels, never centroids.
    need(np.max(abs(uv - np.rint(uv))) < 1e-6, "not_native_sample")
    u, v = np.rint(uv).T
    raw = obs.code + cam["d_cx"]
    need(np.max(abs(raw*64 - np.rint(raw*64))) < 1.e-6, "not_native_disparity")
    l = sample(grid, u, v, 0)
    r = sample(grid, u - raw, v, 1)
    # The right row is not an additional measured coordinate. Its residual
    # vertical offset remains a diagnostic only.
    change = l-r
    edge = np.stack([sample(grid, *points.T, eye)
                     for eye, points in enumerate(packet.stroke.target)])
    need(edge.shape == packet.stroke.target.shape and len(edge) == 2, "missing_eye")
    return l/focal, change, edge


def corrected(packet, delta, sign):
    need(sign in (-1, 1), "expected_paired_sign")
    direction, disparity, edge = delta
    obs = packet.samples
    direction_ray = obs.ray.copy()
    direction_ray[:, :2] += sign*direction
    code = obs.code + sign*disparity[:, 0]
    need(np.all(code > 0), "negative_depth")
    samples = replace(obs, ray=direction_ray, code=code)
    stroke = replace(packet.stroke, target=packet.stroke.target + sign*edge)
    return replace(packet, samples=samples, stroke=stroke)


def shifts(state, grid, transfer):
    evidence = state.evidence
    view = Snapshot.observe(state.chart, evidence.eyes, *evidence.observed, state.proposal)
    initial, packet = view.pose, view.packet
    delta = offsets(packet, grid)
    zero, _ = packet.fit(initial)
    def fit(sign):
        trial, _ = corrected(packet, delta, sign).fit(initial)
        pose = transfer(initial, zero, trial)
        return measure.geometry(pose.side[[1,2,0]], pose.points(), pose.cam)
    # Compute both before any comparison. A failure in either fit vetoes
    # the pair rather than silently removing an unfavourable direction.
    models = [fit(1), fit(-1)]
    _, change, edge = delta
    diag = dict(count=len(change), edges=edge.shape[1],
                median_px=float(np.median(change[:, 0])),
                abs_p95_px=float(np.percentile(abs(change[:, 0]), 95)),
                vertical_p95_px=float(np.percentile(abs(change[:, 1]), 95)),
                stroke_p95_px=float(np.percentile(np.linalg.norm(edge, axis=-1), 95)))
    return models, diag
