"""Recover the derivative of a planar print warp from observed intensity.

The old box projections are only search coordinates. Neither their implied
derivative nor the fitted material coordinates are used as observations.
"""
from dataclasses import dataclass

import cv2
import numpy as np

from surface_metric import Patch, Refusal, Surface, need, project


SIDE = 96
SQUARE = np.float32([[0, 0], [95, 0], [95, 95], [0, 95]])
SITES = np.stack(np.meshgrid(*[np.linspace(20., 75., 4)]*2), axis=-1).reshape(-1, 2)
CHECK = np.stack(np.meshgrid(*[np.arange(18., 78.)]*2), axis=-1).reshape(-1, 2)


def _band(image):
    return cv2.GaussianBlur(image, (0, 0), .9) - cv2.GaussianBlur(image, (0, 0), 4.)


def _cc(a, b):
    x, y = a - a.mean(), b - b.mean()
    return float((x*y).sum()/max(1.e-8, np.sqrt((x*x).sum()*(y*y).sum())))


def _texture(image):
    # The two directions must both be constrained. A stripe or flat region
    # must not inherit an apparently precise derivative from the initial box.
    roi = np.s_[18:78, 18:78]
    need(np.std(image[roi]) >= 2., "weak_print")
    u = (CHECK - 47.5)/30.
    x, y = u.T
    dx = cv2.Sobel(image, cv2.CV_32F, 1, 0)[roi].ravel()
    dy = cv2.Sobel(image, cv2.CV_32F, 0, 1)[roi].ravel()
    z = dx*x + dy*y
    cols = np.column_stack((x*dx, y*dx, dx, x*dy, y*dy, dy, x*z, y*z))
    eig = np.linalg.eigvalsh(cols.T @ cols)
    need(eig[0] > 1.e-4*eig[-1], "ambiguous_print_gradient")


def _forward(a, b):
    scores = cv2.matchTemplate(b[10:-10, 10:-10], a[18:-18, 18:-18], cv2.TM_CCOEFF_NORMED)
    y, x = np.unravel_index(np.argmax(scores), scores.shape)
    peak = scores[y, x]
    need(peak >= .48 and 0 < min(x, y) and max(x, y) < 16, "no_unique_peak")
    v, u = np.indices(scores.shape)
    need(scores[(v-y)**2 + (u-x)**2 >= 16].max() < peak - .04, "repeated_print")
    initial = np.eye(3, dtype=np.float32)
    initial[:2, 2] = (x-8, y-8)
    mask = np.zeros((SIDE, SIDE), "u1")
    mask[12:-12, 12:-12] = 255
    try:
        quality, h = cv2.findTransformECC(a, b, initial, cv2.MOTION_HOMOGRAPHY,
                                         (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS,
                                          60, 1.e-6), mask, 5)
    except cv2.error as exc:
        if exc.code != cv2.Error.StsNoConv:
            raise
        raise Refusal("warp_not_converged") from None
    need(quality >= .58, "low_fit_correlation")
    mapped, jac = project(h, SITES)
    stretch = np.linalg.svd(jac, compute_uv=False)
    need(np.all((mapped > 4.) & (mapped < 91.)) and stretch.min() > .60
         and stretch.max() < 1.5, "weak_warp_extent")
    return h.astype(float)


def register(a, b):
    """Two independent optimizations. No inverse of a fit is its witness."""
    first, second = _band(a), _band(b)
    _texture(first)
    _texture(second)
    ab, ba = _forward(first, second), _forward(second, first)
    for cycle in (ba @ ab, ab @ ba):
        back, jac = project(cycle, SITES)
        need(np.percentile(np.linalg.norm(back-SITES, axis=1), 90) < 1.5 and
             np.percentile(np.linalg.norm(jac-np.eye(2), axis=(1, 2)), 90) < .075,
             "inverse_warp_disagreement")
    return ab


@dataclass(frozen=True, repr=False)
class Panel:
    quad: np.ndarray
    origin: np.ndarray
    train: np.ndarray
    held: tuple
    surface: Surface

    def rectified(self):
        mapping = cv2.getPerspectiveTransform(SQUARE, np.float32(self.quad))
        local = mapping.copy()
        local[:2] -= self.origin[:, None]*local[2]
        result = cv2.warpPerspective(self.train, local, (SIDE, SIDE),
                                    flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
        return mapping, result

    def inspect(self, uv, eye):
        local = uv - self.origin
        if eye:
            # Predict the untouched RIGHT location from the uncorrected
            # native plane, never from fitted offsets or right-eye corners.
            local[:, 0] -= self.surface.disparity(uv) + self.surface.camera.d_cx
        image = self.held[eye]
        need(np.all((local >= 1.) & (local < [image.shape[1]-2, image.shape[0]-2])),
             "held_border")
        grid = np.float32(local.reshape(60, 60, 2))
        return _band(cv2.remap(image, grid, None, cv2.INTER_LINEAR))


def _held(a, b):
    need(_cc(a, b) >= .55, "held_print_disagreement")
    votes = np.zeros((3, 3), bool)
    for i, j in np.ndindex(votes.shape):
        tile = np.s_[20*i:20*i+20, 20*j:20*j+20]
        x, y = a[tile], b[tile]
        votes[i, j] = min(x.std(), y.std()) >= 2. and _cc(x, y) >= .45
    need(votes.sum() >= 4 and votes.any(0).sum() >= 2 and votes.any(1).sum() >= 2,
         "held_print_coverage")


def _supported(surface, xy):
    hull = cv2.convexHull(np.float32(surface.support))
    # At most half a 7x7 native tile outside the hull of selected tile centres.
    return np.array([cv2.pointPolygonTest(hull, tuple(p), True) >= -3.5 for p in xy])


@dataclass(frozen=True, repr=False)
class Match:
    first: tuple
    second: tuple
    matrix: np.ndarray
    patch: Patch


def match(a, b, first, second):
    pa, left_a = a.rectified()
    pb, left_b = b.rectified()
    h = pb @ register(left_a, left_b) @ np.linalg.inv(pa)
    x, _ = project(pa, CHECK)
    y, _ = project(h, x)
    for eye in (0, 1):
        _held(a.inspect(x, eye), b.inspect(y, eye))
    x, _ = project(pa, SITES)
    y, _ = project(h, x)
    keep = _supported(a.surface, x) & _supported(b.surface, y)
    patch = Patch.build(a.surface, b.surface, h, x[keep])
    return Match(tuple(sorted(first)), tuple(sorted(second)), h, patch)


def verify_cycle(ab, bc, ac):
    """Check the held pose only after the two-pose training estimates exist."""
    triangles = [(a, b, c) for a in ab for b in bc for c in ac
                 if a.first == c.first and a.second == b.first and b.second == c.second]
    need(triangles, "no_common_wall")
    # Do not let an unmatched second wall influence any training or test score.
    # A held view may veto the fold but must never select a subset to fit.
    need(len(triangles) == len(ab) == len(bc) == len(ac), "extra_unclosed_wall")
    for a, b, c in triangles:
        curved = b.matrix @ a.matrix
        direct = c.matrix
        x = a.patch.xy
        via, j = project(curved, x)
        end, k = project(direct, x)
        d = np.linalg.inv(k) @ j
        need(np.percentile(np.linalg.norm(end-via, axis=1), 90) <= 1.5 and
             np.percentile(np.linalg.norm(d-np.eye(2), axis=(1, 2)), 90) <= .08,
             "unclosed_pixel_cycle")
