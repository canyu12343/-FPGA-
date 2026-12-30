"""A single shared inverse scale. All intensity comparisons are at a fixed midpoint."""
from dataclasses import dataclass

import numpy as np

from ...panels import need
from . import support as s

# Work in nominal peak-floor disparity shift (pixels). One lattice for all
# controls, with an outer ambiguity check wider than the allowed update.
STEP = 1./8.
GRID = np.arange(-16, 17)*STEP
ZERO = len(GRID)//2
CODE = 1./64.
V, U = np.mgrid[-3:4, -3:4]
# Avoid privileging integer left-pixel phases. The other eye is interpolated
# at exactly the same physical samples, including the small floor shear.
U = U + np.where(V % 2, -.25, .25)


def cubic(image, x, y):
    """Continuous Catmull-Rom on a row. Callers reserve a physical border."""
    i = np.floor(x).astype(int)
    need(i.min() >= 1 and i.max()+2 < image.shape[1] and y.min() >= 0 and y.max() < image.shape[0],
         "outside_band")
    t = x-i
    a, b, c, d = (image[y, i+k].astype(float) for k in (-1, 0, 1, 2))
    return b + .5*t*(c-a+t*(2.*a-5.*b+4.*c-d+t*(3.*(b-c)+d-a)))


def contrast(a):
    """Assess horizontal texture and reject small repeated motifs."""
    std = a.std(axis=(1, 2))
    diff = [np.mean((a[:, :, lag:]-a[:, :, :-lag])**2, axis=(1, 2)) for lag in (1, 2, 3, 4)]
    return ((std >= 4.) & (np.min(diff, axis=0) >= 2.**2)
            & (((a > 1.) & (a < 254.)).mean(axis=(1, 2)) >= .9))


def normalized(a):
    flat = a.reshape(len(a), -1)
    centered = flat-flat.mean(axis=1, keepdims=True)
    return centered / np.sqrt((centered**2).mean(axis=1, keepdims=True)+2.**2)


@dataclass(frozen=True, repr=False)
class Patch:
    x: np.ndarray
    y: np.ndarray
    q: np.ndarray
    unit: np.ndarray
    peak: float

    @classmethod
    def build(cls, cam, up, h, ids):
        x = s.X[ids, None, None]+U
        y = s.Y[ids, None, None]+V
        dot = (up[0]*(x-cam["cx"])/cam["fx"] + up[1]*(y-cam["cy"])/cam["fy"] + up[2])
        physical = -cam["fx"]*cam["baseline_mm"]*dot/h
        peak = float(physical.max())
        need(float(physical.min()) > 0. and peak > 2., "invalid_floor_depth")
        return cls(x, y, physical+cam["d_cx"], physical/peak, peak)

    def pair(self, eyes, shift):
        # q0 is the *left-coordinate* disparity of the nominal point. With
        # m=x-q0/2 fixed, the baseline-corrected disparity changes by
        # (1/scale-1)*(q0-d_cx). This expression also holds at nonzero roll.
        t = .5*shift*self.unit
        return (cubic(eyes[0], self.x+t, self.y), cubic(eyes[1], self.x-self.q-t, self.y))

    def scan(self, eyes):
        a, b = self.pair(eyes, 0.)
        visible = contrast(a) & contrast(b)
        curve = []
        for shift in GRID:
            u, v = (a, b) if shift == 0. else self.pair(eyes, shift)
            # Bounded per-address influence. Never remove a point according
            # to its error at either competing solution.
            curve.append(self.loss(u, v))
        return np.array(curve).T, visible

    def cost(self, eyes, shift):
        return self.loss(*self.pair(eyes, shift))

    @staticmethod
    def loss(u, v):
        error = np.mean((normalized(u)-normalized(v))**2, axis=1)
        return error/(1.+2.*error)


def minimum(curves):
    """Bounded one-dimensional minimum and a competition check in the full tube."""
    y = curves.mean(0)
    k = int(np.argmin(y))
    need(0 < k < len(GRID)-1, "scale_at_endpoint")
    curvature = y[k-1] - 2.*y[k] + y[k+1]
    need(curvature > 1.e-9, "flat_profile")
    dx = .5*(y[k-1]-y[k+1])/curvature
    shift = float(GRID[k]+STEP*dx)
    need(abs(shift) <= .75, "outside_native_tube")
    other = np.flatnonzero((y <= np.r_[np.inf, y[:-1]]) & (y <= np.r_[y[1:], np.inf])
                           & (abs(GRID-shift) >= 2.*STEP))
    for alt in other:
        diff = curves[:, alt]-curves[:, k]
        need(diff.mean() > max(1.e-6, 3.*diff.std()/np.sqrt(len(diff))), "competing_minimum")
    return shift, float(curvature/STEP**2)


def sensitivity(curves, chosen, clusters):
    """One scalar optimum on a held subset, with spatial cluster sensitivity."""
    x, curvature = minimum(curves)
    k = ZERO + int(np.rint(x/STEP))
    slope = ((curves[:, k+1]-curves[:, k-1])/(2.*STEP)
             + (x-GRID[k])*(curves[:, k-1]-2.*curves[:, k]+curves[:, k+1])/STEP**2)
    _, indices = np.unique(clusters, return_inverse=True)
    groups = np.bincount(indices.ravel(), slope-slope.mean())
    need(len(groups) >= 6, "too_few_regions")
    influence = np.linalg.norm(groups)/(len(slope)*curvature)
    need(influence <= .12, "weak_floor_leverage")
    return dict(shift_px=x, residual_px=x-chosen, sensitivity_px=float(influence),
                regions=len(groups))


def agree(a, b, reason):
    tolerance = max(2.*CODE, 3.*np.hypot(a["sensitivity_px"], b["sensitivity_px"]))
    need(abs(a["shift_px"]-b["shift_px"]) <= tolerance, reason)
