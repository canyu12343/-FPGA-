"""Image-to-plane length comparison, independent of the box dimensions.

The unknowns are effective disparity errors in pixels. Never mutate a Q6
observation, the physical calibration, or an existing geometry solution.
"""
from dataclasses import dataclass

import numpy as np


class Refusal(ValueError):
    """Only fixed, anonymous diagnostic codes may enter the summary."""


def need(ok, why):
    if not ok:
        raise Refusal(why)


def project(h, xy):
    """Pixel homography and its 2x2 differential at each native location."""
    xy = np.asarray(xy, float)
    h = np.asarray(h, float)
    need(h.shape == (3, 3) and np.isfinite(h).all() and xy.ndim == 2 and
         xy.shape[1] == 2 and np.isfinite(xy).all(), "bad_warp")
    p = xy @ h[:, :2].T + h[:, 2]
    need(np.all(p[:, 2] > 1.e-8) or np.all(p[:, 2] < -1.e-8), "warp_pole")
    dst = p[:, :2] / p[:, 2:]
    jac = (h[:2, :2] - dst[:, :, None]*h[2, :2]) / p[:, 2:, None]
    need(np.all(np.linalg.det(jac) > 1.e-7), "warp_reflection")
    return dst, jac


@dataclass(frozen=True)
class Camera:
    fx: float
    fy: float
    cx: float
    cy: float
    d_cx: float
    baseline_mm: float

    @classmethod
    def read(cls, cam):
        obj = cls(**{k: float(cam[k]) for k in cls.__annotations__})
        need(np.isfinite(list(vars(obj).values())).all() and
             min(obj.fx, obj.fy, obj.baseline_mm) > 0, "invalid_calibration")
        return obj

    def rays(self, uv):
        return np.column_stack(((uv[:, 0] - self.cx)/self.fx,
                                (uv[:, 1] - self.cy)/self.fy, np.ones(len(uv))))

    def field(self, uv, disparity):
        """Signed cubic horizontal term, normalized at the farthest right-eye corner.

        disparity = Q6 / 64 - d_cx. The measured right coordinate is fixed
        before estimating any offset. This is a basis, not a lens calibration.
        """
        x = (uv[:, 0] - self.cx - disparity)/self.fx
        y = (uv[:, 1] - self.cy)/self.fy
        right_cx = self.cx - self.d_cx
        a = max(right_cx, 639. - right_cx)/self.fx
        b = max(self.cy, 479. - self.cy)/self.fy
        return x*(x*x + y*y)/(a*(a*a + b*b))


def _tiles(uv):
    """One vote per occupied 7x7 tile, divided among its actual native rays."""
    need(len(uv) >= 36, "few_native_samples")
    key = (uv[:, 1]//7)*128 + uv[:, 0]//7
    order = np.argsort(key, kind="stable")
    start = np.flatnonzero(np.r_[True, np.diff(key[order]) != 0])
    size = np.diff(np.r_[start, len(uv)])
    centroid = np.add.reduceat(uv[order], start, axis=0)/size[:, None]
    dist = ((uv[order] - np.repeat(centroid, size, axis=0))**2).sum(1)
    centers = order[np.lexsort((dist, key[order]))[start[size >= 3]]]
    need(len(centers) >= 12, "few_native_tiles")
    counts = np.repeat(size, size)
    keep = counts >= 3
    return order[keep], 1./counts[keep], uv[centers]


def _coefficient(cam, xy, disparity, votes):
    # Freeze weights under the uncorrected observation. Apply the same
    # plane-fit operator to the measured codes and to the cubic basis.
    center, spread = xy.mean(0), xy.std(0)
    need(np.linalg.eigvalsh(np.cov(xy.T))[0] >= 3.5**2, "native_line_only")
    rays = np.column_stack(((xy-center)/spread, np.ones(len(xy))))
    design = np.column_stack((disparity, np.ones(len(xy)), cam.field(xy, disparity)))
    weights = votes
    for _ in range(8):
        lhs = rays.T * weights
        matrix = lhs @ rays
        need(np.linalg.cond(matrix) < 1.e5, "native_plane_rank")
        x = np.linalg.solve(matrix, lhs @ design)
        err = rays @ x[:, 0] - disparity
        mad = max(1./64., 1.4826*float(np.median(abs(err - np.median(err)))))
        weights = votes*np.minimum(1., 1.345*mad/np.maximum(abs(err), 1.e-8))
    ok = abs(err) < .5
    need(votes[ok].sum() >= .60*votes.sum() and np.median(abs(err)) <= .30,
         "native_plane_residual")
    gradient = x[:2]/spread[:, None]
    coeff = np.vstack((gradient * np.array([[cam.fx], [cam.fy]]),
                       x[2] + (np.array([cam.cx, cam.cy]) - center) @ gradient))
    coeff[:, 1] = (0., 0., 1.)
    return coeff, ok


@dataclass(frozen=True, repr=False)
class Surface:
    camera: Camera
    coeff: np.ndarray
    support: np.ndarray

    @classmethod
    def fit(cls, camera, uv, codes):
        """Full, first four, last four. Codes are unmodified Q6 medians."""
        uv, codes = np.asarray(uv, float), np.asarray(codes, float)
        need(uv.ndim == 2 and uv.shape[1] == 2 and codes.shape == (3, len(uv)),
             "bad_native_shape")
        need(np.isfinite(uv).all() and np.all((uv >= 0) & (uv <= [639, 479])) and
             np.all((codes > 0) & (codes < 6144)), "bad_native_sample")
        offsets = codes/64. - camera.d_cx
        good = ((uv[:, 0] - codes/64. >= 0) & (offsets > 0.)).all(0)
        uv, offsets = uv[good], offsets[:, good]
        ids, votes, _ = _tiles(uv)
        xy = uv[ids]
        fits = [_coefficient(camera, xy, d[ids], votes) for d in offsets]
        common = np.logical_and.reduce([ok for _, ok in fits])
        _, _, support = _tiles(xy[common])
        need(np.linalg.eigvalsh(np.cov(support.T))[0] >= 3.5**2, "insufficient_split_coverage")
        return cls(camera, np.stack([v for v, _ in fits]), support)

    def slope(self, beta, part):
        return self.coeff[part] @ np.array([1., -beta[0], -beta[1]])

    def disparity(self, xy):
        return self.camera.rays(xy) @ self.coeff[0, :, 0]

    def metric(self, xy, beta, part):
        """G = (dX/dp)^T (dX/dp) for X = fx * B * ray / disparity."""
        cam = self.camera
        r = cam.rays(xy)
        dr = np.array([[1./cam.fx, 0.], [0., 1./cam.fy], [0., 0.]])
        m = self.slope(beta, part)
        d = r @ m
        need(np.all(d > .25), "nonpositive_corrected_disparity")
        j = (dr - (r/d[:, None])[:, :, None]*(m @ dr)) * (cam.fx*cam.baseline_mm/d)[:, None, None]
        return j.transpose(0, 2, 1) @ j


@dataclass(frozen=True, repr=False)
class Patch:
    a: Surface
    b: Surface
    xy: np.ndarray
    other: np.ndarray
    jac: np.ndarray

    @classmethod
    def build(cls, a, b, h, xy):
        need(a.camera == b.camera, "mixed_calibration")
        need(len(xy) >= 4 and np.linalg.eigvalsh(np.cov(xy.T))[0] >= 2.**2,
             "narrow_metric_footprint")
        dest, jac = project(h, xy)
        need(np.linalg.eigvalsh(np.cov(dest.T))[0] >= 2.**2, "narrow_metric_footprint")
        return cls(a, b, xy, dest, jac)

    def strain(self, beta, part=0):
        left = self.a.metric(self.xy, beta, part)
        right = self.b.metric(self.other, beta, part)
        transferred = self.jac.transpose(0, 2, 1) @ right @ self.jac
        inv = np.linalg.inv(np.linalg.cholesky(left))
        rel = inv @ transferred @ inv.transpose(0, 2, 1)
        eig, vec = np.linalg.eigh(.5*(rel + rel.transpose(0, 2, 1)))
        need(np.isfinite(eig).all() and np.min(eig) > 0, "singular_metric")
        # Symmetric log stretch. Frobenius norm includes both off-diagonals.
        log = (vec*(.5*np.log(eig))[:, None, :]) @ vec.transpose(0, 2, 1)
        return np.column_stack((log[:, 0, 0], log[:, 1, 1], np.sqrt(2.)*log[:, 0, 1]))


ZERO = (0., 0.)
ARMS = ("offset", "field")
SPREAD_LIMIT = .06109  # previous E97 3 m, 1% disparity stability budget


def _residual(patches, beta, part):
    return np.vstack([patch.strain(beta, part) for patch in patches])


def _objective(r, weights):
    return float(weights @ np.sqrt(1. + (r*r).sum(1)/.02**2))


def estimate(patches, arm, part=0):
    """Estimate only from one edge of a triangle, never from its held visit."""
    need(arm in ARMS and bool(patches), "missing_training_edge")
    dims = 1 if arm == "offset" else 2
    weights = np.concatenate([np.full(len(p.xy), 1./(len(p.xy)*len(patches))) for p in patches])
    beta = np.zeros(2)
    residual = _residual(patches, beta, part)
    for _ in range(12):
        diff = []
        for v in np.eye(2)[:dims]*1.e-4:
            diff.append((_residual(patches, beta+v, part) -
                         _residual(patches, beta-v, part)).ravel()/2.e-4)
        jac = np.stack(diff, axis=1)
        w = weights/np.sqrt(1. + (residual**2).sum(1)/.02**2)
        jw = jac.T*np.repeat(w, 3)
        normal = jw @ jac
        values = np.linalg.eigvalsh(normal)
        need(values[0] >= .0025**2 and values[-1] <= 50.**2*values[0], "unobservable_field")
        step = np.linalg.solve(normal, -jw @ residual.ravel())
        if np.max(abs(step)) < 1.e-6:
            break
        old = _objective(residual, weights)
        for gain in (1., .5, .25, .125, .0625, .03125):
            trial = beta.copy()
            trial[:dims] += step*gain
            if abs(trial).sum() >= 1.:
                continue
            new = _residual(patches, trial, part)
            if _objective(new, weights) < old:
                beta, residual = trial, new
                break
        else:
            raise Refusal("offset_limit" if abs(beta[:dims]+step).sum() >= 1. else "unstable_fit")
    else:
        raise Refusal("no_convergence")
    need(np.isfinite(beta).all() and abs(beta).sum() < .999, "offset_limit")
    return beta


def score(patches, beta, part=0):
    """Equal weight per wall. Percent log length discrepancies, no labels."""
    need(bool(patches), "missing_test_edge")
    rows = []
    for p in patches:
        s = p.strain(beta, part)
        scale = .5*(s[:, 0]+s[:, 1])
        shear = np.hypot(.5*(s[:, 0]-s[:, 1]), s[:, 2]/np.sqrt(2.))
        worst = abs(scale) + shear
        rows.append([np.median(worst), np.percentile(worst, 90), np.median(abs(scale)),
                     np.median(shear)])
    return np.mean(rows, axis=0)*100.


def spread_check(patches, arm, beta):
    need(score(patches, beta)[1] <= 10., "incompatible_print_geometry")
    # The full and two temporal estimates use identical rays and pixel warps.
    # These are consistency checks on the extra evidence, not independent scenes.
    halves = [estimate(patches, arm, part) for part in (1, 2)]
    return max(float(abs(a-b).sum()) for a, b in
               ((halves[0], halves[1]), (beta, halves[0]), (beta, halves[1])))


def train(patches, arm):
    beta = estimate(patches, arm)
    spread = spread_check(patches, arm, beta)
    need(spread <= SPREAD_LIMIT, "temporal_disagreement")
    return beta, spread
