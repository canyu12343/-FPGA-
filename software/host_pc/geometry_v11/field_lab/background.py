"""Optional two-eye background support, restricted to proposal generation.

Reproject old brightness only. A nearest-pixel comparison with an old depth
may nominate a changed region. Never replace the current metric measurements,
rays, gravity, focal length or geometry with a transformed background.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from .. import field_backdrop, field_corner, field_reference, measure
from ..panels import need


def warp(x, matrix):
    return cv2.perspectiveTransform(np.asarray(x, float)[None], matrix)[0]


def pair_fit(pairs, shape):
    need(len(pairs) == 2, "both_eyes_required")
    scale = np.array(shape[::-1], float)
    x, y = (np.vstack(v).astype(float) for v in zip(*pairs))
    need(len(x) >= 64 and np.isfinite(x).all() and np.isfinite(y).all(), "sparse_match")
    side = np.repeat([0, 1], [len(old) for old, _ in pairs])
    tiles = np.floor(8.*x/scale).astype(int)
    fold = tiles[:, 0] % 2+2*(tiles[:, 1] % 2)
    corners = np.array([[0, 0], [1, 0], [1, 1], [0, 1.]])*scale

    def estimate(select):
        matrix, mask = cv2.findHomography(x[select], y[select], cv2.RANSAC, 2.)
        need(matrix is not None and np.isfinite(matrix).all() and mask.sum() >= 24,
             "no_global_alignment")
        z = corners@matrix[2, :2]+matrix[2, 2]
        need(min(z) > .75 and max(z) < 1.25 and np.linalg.det(matrix) > 0., "invalid_warp")
        return matrix

    mat = estimate(np.ones(len(x), bool))
    bounds = warp(corners, mat)
    maximum = float(np.max(np.linalg.norm(bounds-corners, axis=1)))
    need(maximum < np.linalg.norm(scale)/16., "unrelated_scene")
    spread = 0.
    residual = np.empty_like(x)
    for k in range(4):
        held = fold == k
        need(min(np.sum(held & (side == eye)) for eye in (0, 1)) >= 4, "limited_tiles")
        other = estimate(~held)
        residual[held] = warp(x[held], other)-y[held]
        spread = max(spread, float(np.max(np.linalg.norm(warp(corners, other)-bounds, axis=1))))
    need(spread < 4., "unsupported_warp")
    centers, stats = [], []
    err = np.linalg.norm(residual, axis=1)
    for eye in range(2):
        sample = side == eye
        med, high = np.percentile(err[sample], [50, 90])
        need(med < .75 and high < 2., "inconsistent_alignment")
        clean = x[sample & (err < 1.5)]
        occupied = len(np.unique(np.floor(4.*clean/scale), axis=0))
        need(occupied >= 5 and min(np.ptp(clean, axis=0)/scale) > .4, "local_match_only")
        centers.append(np.median(residual[sample], axis=0))
        stats.append(dict(median_px=float(med), p90_px=float(high), tiles=occupied))
    delta = float(np.linalg.norm(centers[0]-centers[1]))
    need(delta < .5, "eyes_disagree")
    return mat, dict(eyes=stats, differential_px=delta, max_shift_px=maximum,
                     corner_spread_px=spread, metric_source="current_native_only")


def light(old, current, xy, matrix):
    """Learn a light transform from scene correspondences instead of the box."""
    src, dst = xy
    stable = np.linalg.norm(warp(src, matrix)-dst, axis=1) < 1.5
    cover = np.zeros(old.shape, dtype=np.uint8)
    for u, v in np.rint(dst[stable]).astype(int):
        cv2.circle(cover, (u, v), 9, 1, -1)
    back = cv2.warpPerspective(old.astype("f"), matrix, old.shape[::-1])
    select = ((cover != 0) & (back > 10) & (back < 245) & (current > 10) & (current < 245))
    x, y = back[select].astype(float), current[select].astype(float)
    need(len(y) >= 400 and np.std(x) > 8., "weak_light_sample")
    design = np.column_stack((x, np.ones(len(y))))
    theta = np.array([1., 0.])
    for _ in range(6):
        residual = y-design@theta
        noise = max(1.5, float(np.median(abs(residual))*1.4826))
        weight = 1./(1.+(residual/(noise*2.))**2)
        theta = np.linalg.solve((design.T*weight)@design, (design.T*weight)@y)
    need(.5 < theta[0] < 2. and abs(theta[1]) < 64. and noise < 10., "illumination_mismatch")
    return theta[0]*back+theta[1], float(theta[0]), float(theta[1]), noise


@dataclass(frozen=True)
class Alignment:
    matrix: np.ndarray
    lights: tuple
    valid: np.ndarray
    reference: tuple
    proof: dict


def align(old, eyes, features, chart, support):
    need(old.cam == chart.cam, "different_calibration")
    need(abs(old.old["height_mm"]/chart.h-1.) < .08
         and abs(old.old["down_deg"]-support["down_deg"]) < 3., "other_view")
    pairs = [field_backdrop.correspondences(a, b) for a, b in
             zip(old.features, features, strict=True)]
    matrix, report = pair_fit(pairs, eyes[0].shape)
    lights = tuple(light(*args, matrix) for args in zip(old.images, eyes, pairs, strict=True))
    h, w = eyes[0].shape
    mask = cv2.warpPerspective(np.ones((h, w), "f"), matrix, (w, h)) > .9999
    valid = cv2.erode(mask.astype("u1"), np.ones((7, 7), "u1"),
                      borderType=cv2.BORDER_CONSTANT, borderValue=0) > 0
    return Alignment(matrix, lights, valid, old.depth, report)


def best_reference(blanks, eyes, chart, support):
    features = tuple(field_reference.features(im) for im in eyes)
    choices = []
    for old in blanks:
        try:
            scene = align(old, eyes, features, chart, support)
        except measure.NUMERIC:
            continue
        score = max(s["p90_px"] for s in scene.proof["eyes"])
        choices.append((score, scene))
    need(choices, "no_compatible_background")
    return min(choices, key=lambda row: row[0])[1]


def surface(chart, frames, eyes, match):
    """Find a coherent inverse-depth band even when shadows touch the carton."""
    q, valid = field_corner.observed(frames)
    y, x = np.nonzero(valid & match.valid)
    need(len(x) >= 120, "few_observations")
    d = q[y, x].astype(float)/64.
    u, v, a = chart.chart(np.column_stack([x, y]), d)
    rise = chart.h*a/chart.B-v
    cloud = field_corner.Cloud(u, v, a, rise)
    h, w = q.shape
    mapped = warp(np.column_stack((x, y)), np.linalg.inv(match.matrix))
    i, j = np.rint(mapped).astype(int).T
    good = (i >= 0) & (i < w) & (j >= 0) & (j < h)
    i, j = i.clip(0, w-1), j.clip(0, h-1)
    seen = good & match.reference[1][j, i]
    prior = match.reference[0][j, i]/64.
    closer = seen & (d-prior > np.maximum(.60, .05*prior))
    change = []
    for im, (bg, _, _, noise) in zip(eyes, match.lights, strict=True):
        active = abs(im-bg) > max(6., 3.*noise)
        change.append(cv2.boxFilter(active.astype("f"), -1, (7, 7)))
    col = np.rint(x-d).astype(int)
    overlap = (col >= 0) & (col < w)
    col = col.clip(0, w-1)
    diff = np.minimum(change[0][y, x], change[1][y, col])
    # Keep tops above the camera, including negative virtual rows.
    positive = (overlap & match.valid[y, col] & (a > 1.) & (rise > 7.)
                & (abs(u) < 2*w) & (diff > .25))
    elevation = chart.B*rise/np.maximum(a, 1.)
    seed = positive & closer & (v > -.4*chart.h*a/chart.B) & (elevation > 25.)
    need(seed.sum() >= 120, "no_measured_change")
    # Vote by relative disparity to prevent a far wall dominating Euclidean Z.
    bins, freq = np.unique(np.rint(np.log(a[seed])/.035).astype(int), return_counts=True)
    mass = np.maximum(0., 1.-((bins[:, None]-bins)/6.)**2)**2@freq
    center = float(np.exp(bins[np.argmax(mass)]*.035))
    main = seed & (abs(a/center-1.) < .24)
    need(main.sum() >= 100, "incoherent_change")
    height = float(np.percentile(elevation[main], 94))
    main &= elevation < 1.16*height
    left, right = np.percentile(u[main], [1., 99.])
    need(right-left > 25., "short_change")
    extend = (positive & (closer | (~seen & (diff > .6))) & (u >= left-10.)
              & (u <= right+10.) & (elevation < 1.12*height) & (abs(a/center-1.) < .21))
    return cloud.select(main | extend), height
