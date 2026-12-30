"""Optional floor translation before a printed-carton series, never a visit.

Only the currently certified cuboid and the two calibrated eyes enter here.
A projected starting position is not a measured location. The operator must
check the unobstructed path and support, then request new live observations.
"""
from math import isfinite
from time import perf_counter
from typing import NamedTuple

import numpy as np

from ...optics.projective import Pose
from ...panels import need
from ...quality import pose_advice as q
from .. import multiview, tour
from . import printed


# Distances along the support plane in mm, not changes of depth or range.
STEPS = tuple(s*d for d in (100, 200, 300, 400, 500, 600, 800, 1000) for s in (-1, 1))
SAMPLES = (0, -25, 25)
MAX_CHECKS = 5


class _Projection(NamedTuple):
    # Planner inputs only. No Measurement, session, exposure or position.
    spans: tuple
    facing: tuple


def _view(pose, ray):
    order = [1, 2, 0] if pose.side[1] >= pose.side[2] else [2, 1, 0]
    return _Projection(tuple(pose.side[order]), tuple(abs(pose.axes[order] @ ray)/np.linalg.norm(ray)))


def _axis(pose, cam, shape):
    mid = np.array([.5*cam["baseline_mm"], 0., 0.])
    ray = pose.center-mid
    up = pose.axes[0]
    base = ray-.5*pose.side[0]*up
    # The origin is the midpoint between the camera centres. Project the
    # bottom-centre ray into the current support plane, not onto camera Z.
    height = -(base @ up)
    flat = base+height*up
    span = np.linalg.norm(flat)
    need(up[1] < -.45 and height > abs(mid @ up) and flat[2] > 0.
         and span > .25*np.linalg.norm(ray), "ambiguous_floor_axis")
    current = _view(pose, ray)
    need(np.shape(shape.spans) == np.shape(shape.facing) == (3,)
         and np.allclose(current.spans, shape.spans)
         and np.allclose(current.facing, shape.facing)
         and np.isclose(np.linalg.norm(ray), shape.distance), "pose_mismatch")
    return mid, flat/span


def _framed(points, cam):
    """Both eyes, the 8 px border and the open disparity interval.

    At positive depths these are affine half-spaces after multiplying by Z.
    Thus checking both ends of a straight translation protects the segment
    against projection clipping. It says nothing about physical obstacles.
    """
    x, y, z = np.moveaxis(points, -1, 0)
    fx, fy, b = cam["fx"], cam["fy"], cam["baseline_mm"]
    disparity = fx*b+cam["d_cx"]*z
    left = fx*x+cam["cx"]*z
    v = fy*y+cam["cy"]*z
    return ((z > 60.) & (disparity > z) & (disparity < 94.*z)
            & (left-disparity >= 8.*z) & (left < (cam.get("width", 640)-8.)*z)
            & (v >= 8.*z) & (v < (cam.get("height", 480)-8.)*z)).all(axis=-1)


def _spread(pose, cam, centres, mid):
    """Cheap optimistic screen. Only the original planner can qualify a move.

    Over one half-turn, a shared bottom corner bounds both visible wall
    widths in the left eye. Each wall must also face the rig midpoint.
    Opposite pairs under a half-turn share a parity. A three-stop route
    must span at least two 15-degree gaps inside one parity class.
    """
    half = int(90/q.STEP)
    axes = tour._rotation(pose)[tour.ZERO-half:tour.ZERO+half]
    offsets = ((np.arange(8)[:, None] & [1, 2, 4]) > 0).astype(float)-.5
    corners = (offsets*pose.side) @ axes
    valid = _framed(centres[:, None, None, :]+corners, cam)
    dot = (centres-mid) @ axes[:, 1:].reshape(-1, 3).T
    dot = dot.reshape(len(centres), len(axes), 2)
    valid &= (abs(dot) > pose.side[1:]*.5).all(axis=-1)
    i = 2*(dot[..., 0] < 0)+4*(dot[..., 1] < 0)
    at = np.arange(len(axes))
    f = np.array([cam["fx"], cam["fy"]])

    def pixel(bit):
        xyz = centres[:, None, :]+corners[at, i ^ bit]
        return xyz[..., :2]*f/np.maximum(60., xyz[..., 2:])

    start = pixel(0)
    vertical = pixel(1)-start
    for bit in (2, 4):
        edge = pixel(bit)-start
        area = abs(vertical[..., 0]*edge[..., 1]-vertical[..., 1]*edge[..., 0])
        longest = np.maximum(np.linalg.norm(vertical, axis=-1), np.linalg.norm(edge, axis=-1))
        valid &= area >= (q.MIN_SPAN-1.e-7)*longest
    yaw = np.degrees(np.arctan2(abs(dot[..., 0]), abs(dot[..., 1])))
    if max(pose.side[1:]) <= (1.+multiview.MAX_SPREAD)*min(pose.side[1:]):
        yaw = np.minimum(yaw, 90.-yaw)
    best = np.zeros(len(centres))
    for group in (False, True):
        mask = valid & (((i == 0) | (i == 6)) == group)
        gap = np.where(mask, yaw, -1.).max(1)-np.where(mask, yaw, 91.).min(1)
        best = np.maximum(best, gap)
    return best


def _candidates(points, pose, cam, mid, axis):
    if not _framed(points, cam):
        return ()
    offsets = np.asarray(STEPS)[:, None]+SAMPLES
    # At the nearest sampled endpoint, motion must still be towards the
    # same projected rig centre in both eyes. Do not cross it or invent yaw.
    locations = pose.center+offsets[..., None]*axis
    projected = locations-mid
    keep = ((projected @ axis > abs(mid @ axis))
            & (projected @ axis > .25*np.linalg.norm(projected, axis=-1))
            & _framed(points+offsets[..., None, None]*axis, cam)).all(1)
    ids = np.flatnonzero(keep)
    if not len(ids):
        return ()
    spread = _spread(pose, cam, locations[ids, 0], mid)
    # Prefer the shortest moves once there is room for two turns and
    # feedback. Below that, try the less constrained views first.
    ranked = [(min(float(gap), 54.), -abs(STEPS[i]), -STEPS[i])
              for i, gap in zip(ids, spread) if gap >= 2*multiview.MIN_SEPARATION-1.e-7]
    return tuple(-v[2] for v in sorted(ranked, reverse=True))


def suggest(corners, cam, shape, *, deadline=None):
    """Return only a trial displacement, or None if no bounded advice.

    deadline is an optional absolute perf_counter time. Each printed.start
    is indivisible. The live caller must independently recheck age and
    lineage at handoff. No result is an instruction to begin capture.
    """
    def expired():
        return deadline is not None and (not isfinite(deadline) or perf_counter() >= deadline)

    if expired():
        return None
    _axis(Pose.read(np.asarray(corners, float), cam), cam, shape)
    if printed.start(corners, cam, shape)[0] != "absent" or expired():
        return None
    return after_absent(corners, cam, shape, expired=expired)


def after_absent(corners, cam, shape, *, expired):
    """Same-request fallback. The caller has already checked printed.start."""
    if expired():
        return None
    points = np.asarray(corners, float)
    pose = Pose.read(points, cam)
    mid, axis = _axis(pose, cam, shape)
    remaining = MAX_CHECKS
    for move in _candidates(points, pose, cam, mid, axis):
        if remaining < len(SAMPLES):
            break
        for offset in SAMPLES:
            if expired():
                return None
            moved = points+(move+offset)*axis
            target = Pose.read(moved, cam)
            projected = _view(target, target.center-mid)
            remaining -= 1
            if not printed.possible(moved, cam, projected):
                break
        else:
            if expired():
                return None
            return dict(direction="nearer" if move < 0 else "farther", move_mm=abs(move),
                        simulated=True, diagnostic_only=True, first_unrecorded=True,
                        check_clear_path=True, recheck_required=True,
                        metric_authorized=False, accuracy_verified=False)
    return None
