"""Robust fit of Q6 disparity against a supplied dimensionless trajectory.

Only two equally shaped (exposure, point) arrays reach the estimator.
It never receives a length, true angle, noise, label, rig or scene.
"""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Fit:
    slope: float
    offset_px: float
    spread: float


def solve(inverse_z, q6, *, offset=False):
    """Fit d = a*x [+ b], x = 1/(Z/H); code zero means no observation.

    Each frame has unit mass before robust weighting. The spread is a
    conditioning diagnostic, not an independent-sample uncertainty estimate.
    """
    x = np.asarray(inverse_z, dtype=float)
    raw = np.asarray(q6)
    if (x.ndim != 2 or raw.shape != x.shape or not x.size or raw.dtype.kind not in "iu"
            or not np.isfinite(x).all() or (x <= 0.).any()
            or (raw < 0).any() or (raw >= 96*64).any()):
        raise ValueError("bad_observation")
    use = raw > 0
    count = use.sum(axis=1, keepdims=True)
    if (count == 0).any():
        raise ValueError("empty_exposure")
    mass = use/count
    y = raw.astype(float)/64.
    a, b = float(np.median(y[use]/x[use])), 0.
    for _ in range(10):
        residual = y-(a*x+b)
        weight = mass/(1.+(residual/.30)**2)
        total = weight.sum()
        mx = (weight*x).sum()/total
        spread = np.sqrt((weight*(x-mx)**2).sum()/total)/mx
        if offset:
            if not spread > 1.e-8:
                raise ValueError("offset_not_observable")
            my = (weight*y).sum()/total
            a = (weight*(x-mx)*(y-my)).sum()/(weight*(x-mx)**2).sum()
            b = my-a*mx
        else:
            a = (weight*x*y).sum()/(weight*x*x).sum()
    if not (np.isfinite(a) and a > 0. and np.isfinite(b)):
        raise ValueError("nonphysical_scale")
    return Fit(float(a), float(b), float(spread))
