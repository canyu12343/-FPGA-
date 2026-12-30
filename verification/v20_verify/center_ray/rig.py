"""A relative-camera hypothesis from stationary background pairs, without depth.

The two cameras have their registered intrinsics and baseline length. Express
the right camera as R (X - B b) in left coordinates, with ||b||=1. Only the
five relative orientation degrees of freedom are fitted. A horizontal change
of principal point with parallel cameras is unobservable by this procedure.
"""
from dataclasses import dataclass

import cv2
import numpy as np

from geometry_v11.panels import need


@dataclass(frozen=True)
class Rig:
    rotation: np.ndarray
    direction: np.ndarray

    @classmethod
    def at(cls, param):
        values = np.asarray(param, float)
        need(values.shape == (5,) and np.isfinite(values).all(), "invalid_pose")
        axis = np.r_[1., values[3:]]
        return cls(cv2.Rodrigues(values[:3])[0], axis / np.linalg.norm(axis))

    def project(self, cam, points):
        """Project into the actual right camera, with the stored cx convention."""
        q = (np.asarray(points) - self.direction * cam["baseline_mm"]) @ self.rotation.T
        need(np.min(q[:, 2]) > 0., "behind_right_eye")
        return (q[:, :2] / q[:, 2:] * [cam["fx"], cam["fy"]]
                + [cam["cx"] - cam["d_cx"], cam["cy"]])


NOMINAL = Rig.at(np.zeros(5))


def tracks(first, last):
    """A match has to close in two eyes across two disjoint exposure averages."""
    import landmarks
    chain = landmarks.matches(first, last)
    ok = (np.linalg.norm(chain[:, 0] - chain[:, 1], axis=-1) <= .5).all(axis=1)
    return np.mean(chain[ok], axis=1)


def rays(pairs, cam):
    a = np.asarray(pairs, float)
    need(a.ndim == 3 and a.shape[1:] == (2, 2) and np.isfinite(a).all(), "invalid_pair")
    principal = [[cam["cx"], cam["cy"]], [cam["cx"] - cam["d_cx"], cam["cy"]]]
    unit = (a - principal) / [cam["fx"], cam["fy"]]
    return np.concatenate([unit, np.ones((*unit.shape[:2], 1))], axis=2)


def error(rig, xy, cam):
    # Point-to-epipolar-line distance along the observed right column, in rows.
    lines = np.cross(rig.direction, xy[:, 0]) @ rig.rotation.T
    need(len(lines) and np.min(abs(lines[:, 1])) > .5, "unresolved_epipolar_line")
    return cam["fy"] * np.einsum("ij,ij->i", lines, xy[:, 1]) / lines[:, 1]


def fit(observations, cam):
    """Local robust 5-DOF solution. Do not infer a focal length or a new B."""
    need(len(observations) >= 2, "few_views")
    pairs = np.concatenate(observations)
    need(len(pairs) >= 30, "few_matches")
    # Repeated texture in a small area of one exposure gets one spatial vote.
    group = np.repeat(np.arange(len(observations)), [len(q) for q in observations])
    _, codes, count = np.unique(np.c_[group, pairs[:, 0] // 40], axis=0,
                                return_inverse=True, return_counts=True)
    area = 1. / count[codes.ravel()]
    xy = rays(pairs, cam)
    # A single planar homography can have multiple physical decompositions
    # even when the derivative of one solution has full column rank.
    design = (xy[:, 1, :, None] * xy[:, 0, None, :]).reshape(-1, 9)
    need(np.linalg.matrix_rank(design, tol=1.e-8) >= 8, "unobservable_rig")
    x = np.zeros(5)
    # IRLS is only linearly convergent for contaminated tracks. Preserve the
    # angular stopping condition even when 20 reweightings are insufficient.
    for _ in range(100):
        e = error(Rig.at(x), xy, cam)
        eps = 1.e-6
        jac = np.column_stack([(error(Rig.at(x + dx), xy, cam)
                                - error(Rig.at(x - dx), xy, cam)) / (2 * eps)
                               for dx in np.eye(5) * eps])
        w = np.sqrt(area / np.hypot(1., e / .125))
        delta, _, rank, _ = np.linalg.lstsq(jac * w[:, None], -e * w, rcond=1.e-7)
        need(rank == 5, "unobservable_rig")
        x += delta
        need(np.linalg.norm(x) < np.deg2rad(2.), "nonlocal_rig")
        if np.linalg.norm(delta) < 1.e-8:
            return Rig.at(x)
    raise ValueError("rig_unsettled")


def med(rig, groups, cam):
    return float(np.median(abs(error(rig, rays(np.concatenate(groups), cam), cam))))


@dataclass(frozen=True)
class Evidence:
    model: Rig
    left_out: tuple
    reduced: bool

    def displacement(self, points, cam):
        ref = NOMINAL.project(cam, points)[:, 0]
        return np.stack([r.project(cam, points)[:, 0] - ref
                         for r in (self.model, *self.left_out)])

    def verdict(self, shifts):
        """Disjoint groups must support the direction and magnitude of transfer."""
        if len(self.left_out) != 2:
            return "no_split"
        if not self.reduced:
            return "no_epipolar_gain"
        spread = np.ptp(shifts, axis=0)
        if np.any(spread >= .5 * abs(shifts[0])) or np.max(spread) > .125:
            return "horizontal_disagreement"
        if np.max(abs(shifts)) > .5:
            return "excessive_transfer"
        return "supported"


def crossfit(others, cam):
    """No frame, feature, pose, filename or class of the target enters this fit."""
    pooled = fit(others, cam)
    first, second = others[::2], others[1::2]
    try:
        a, b = fit(first, cam), fit(second, cam)
        reduced = (med(a, second, cam) < med(NOMINAL, second, cam)
                   and med(b, first, cam) < med(NOMINAL, first, cam))
    except (ValueError, np.linalg.LinAlgError):
        return Evidence(pooled, (), False)
    return Evidence(pooled, (a, b), reduced)
