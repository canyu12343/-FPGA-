"""Reference brightness only, for a nearly stationary stereo rig.

The two cameras share one rigid 2-D correction. Never warp the observation,
borrow disparities, move the calibrated rays or import the earlier floor.
The independent Q6 floor and pose come from the current burst.
"""
import cv2
import numpy as np
from . import field_reference as fixed, field_support, field_rim
from .panels import need


def correspondences(reference, now):
    x, a, shape = reference
    y, b, other = now
    need(shape == other and min(len(x), len(y)) >= 24, "weak_background")
    bf = cv2.BFMatcher()

    def directed(d, e):
        return {(p.queryIdx, p.trainIdx) for p, q in bf.knnMatch(d, e, k=2)
                if p.distance < .75*q.distance}

    pairs = sorted(directed(a, b) & {(j, i) for i, j in directed(b, a)})
    need(len(pairs) >= 24, "few_background_matches")
    i, j = np.array(pairs).T
    return x[i], y[j]


def rigid(x, y):
    # RANSAC selects a rotation. Refit its translation *after* removing
    # scale. No zoom, perspective or free per-camera offset is allowed.
    mat, inlier = cv2.estimateAffinePartial2D(x, y, method=cv2.RANSAC,
                                               ransacReprojThreshold=1.)
    need(mat is not None and inlier.sum() >= .6*len(x), "inconsistent_background")
    r = mat[:, :2]
    scale = np.linalg.norm(r[0])
    need(abs(scale-1.) < .004, "background_scale")
    r /= scale
    mat[:, 2] = np.median(y-x@r.T, axis=0)
    return mat


def residual(x, y, mat):
    return y - (x@mat[:, :2].T + mat[:, 2])


def fit(pairs, shape):
    """Cross-validate in alternating image blocks shared by the two eyes."""
    need(len(pairs) == 2, "both_eyes_required")
    h, w = shape
    x, y = (np.vstack(v) for v in zip(*pairs))
    eye = np.repeat([0, 1], [len(a) for a, _ in pairs])
    tiles = np.floor(x * [8./w, 8./h]).astype(int)
    group = tiles[:, 0] % 2 + 2*(tiles[:, 1] % 2)
    corners = np.array([[0., 0.], [0., h-1.], [w-1., 0.], [w-1., h-1.]])
    gaps = np.zeros_like(x)
    folds = []
    for i in range(4):
        test = group == i
        need(min(np.count_nonzero(test & (eye == e)) for e in (0, 1)) >= 4,
             "local_background_only")
        param = rigid(x[~test], y[~test])
        gaps[test] = residual(x[test], y[test], param)
        folds.append(residual(corners, corners, param))
    mat = rigid(x, y)
    offsets = residual(corners, corners, mat)
    maximum = float(np.linalg.norm(offsets, axis=1).max())
    need(maximum <= 4., "view_changed")
    drift = float(np.linalg.norm(np.asarray(folds)-offsets, axis=2).max())
    need(drift <= .5, "inconsistent_motion")
    stats = []
    for key in (0, 1):
        select = eye == key
        err = np.linalg.norm(gaps[select], axis=1)
        med, high = np.percentile(err, [50, 90])
        need(med < .5 and high < 1.25, "stereo_background_disagreement")
        good = x[select][err < 1.25]
        extent = np.ptp(good, axis=0) / [w, h]
        occupied = len(np.unique(np.floor(good * [4./w, 4./h]), axis=0))
        need(occupied >= 5 and min(extent) > .4, "local_background_only")
        stats.append(dict(count=len(err), median_px=float(med), p90_px=float(high),
                          tiles=occupied))
    bias = [np.median(gaps[eye == side], axis=0) for side in (0, 1)]
    need(np.linalg.norm(bias[0]-bias[1]) <= .5, "differential_eye_shift")
    return mat, dict(eyes=stats, matrix=mat.tolist(), max_motion_px=maximum,
                     fold_spread_px=drift, use="reference_light_only")


class Backdrop:
    def __init__(self, frames, cam):
        self.cam = dict(cam)
        self.old = field_support.estimate(frames, cam)[2]
        self.images = field_rim.data8(frames)[:2]
        self.features = tuple(fixed.features(a) for a in self.images)

    def align(self, data, cam, floor):
        need(cam == self.cam, "other_camera")
        need(abs(self.old["down_deg"]-floor["down_deg"]) < 1. and
             abs(self.old["height_mm"]/floor["height_mm"]-1.) < .05, "other_support")
        pairs = [correspondences(old, fixed.features(im))
                 for old, im in zip(self.features, data[:2], strict=True)]
        shape = self.images[0].shape
        transform, stats = fit(pairs, shape)
        # Supply an explicit eroded overlap mask. Never classify newly
        # visible pixels or interpolation borders as foreground.
        def warp(a):
            return cv2.warpAffine(a, transform, shape[::-1], flags=cv2.INTER_LINEAR)
        coverage = warp(np.ones(shape, np.float32)) >= .9999
        valid = cv2.erode(coverage.astype("u1"), np.ones((5, 5), "u1"),
                          borderType=cv2.BORDER_CONSTANT, borderValue=0).astype(bool)
        aligned = tuple(warp(a.astype(np.float32)) for a in self.images)
        return aligned, valid, stats
