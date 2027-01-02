"""Fit a rectangular footprint from two wall profiles and the far roof edges.

In a level pinhole camera each vertical plane is an affine function of
horizontal bearing in disparity space. The entry depth through two walls
and the roof is the minimum of their three inverse depths. The exit depth
is the maximum of the inverse depths of the two rear walls. Neither the
hinge nor a corner has to be a measured pixel.
"""
from dataclasses import dataclass
import numpy as np

from ...panels import need
from ...joint import lines
from ..support_fit.kinematic import Pose


def params(p, ends):
    """Normalized lengths, and the near-plane denominators in units of Z0."""
    u, theta = p[:2]
    l, r = ends
    c, s = np.cos(theta), np.sin(theta)
    a, b = (r-u)/(c-r*s), (u-l)/(s+l*c)
    return c, s, a, b, c-u*s, s+u*c


def factors(x, coefficients):
    c, s, a, b, m, n = coefficients
    right, left = c-s*x, s+c*x
    return np.minimum(right/m, left/n), np.maximum(right/(m+b), left/(n+a))


def inside(p, cols):
    u, theta, d0, gap = p
    l, r = cols.ends
    if not (l < u < r and np.arctan(-l)+.005 < theta < np.arctan2(1., r)-.005
            and .5 < d0 < 192. and 0. < gap < d0*cols.s.h/cols.s.fb):
        return False
    c, s, a, b, m, n = params(p, cols.ends)
    return min(m, n, a, b) > 0. and max(a, b) <= 2.


def initialize(cols):
    # Use a 2D grid only for the bearing and angle. Inverse distance and
    # projected height are conditional medians, never a dimension prior.
    lo, hi = cols.ends
    angle0, angle1 = np.arctan(-lo), np.arctan2(1., hi)
    u, angle = np.meshgrid(np.linspace(lo, hi, 35)[1:-1],
                           np.linspace(angle0, angle1, 39)[1:-1])
    coef = params((u.ravel()[:, None], angle.ravel()[:, None]), cols.ends)
    sample = np.linspace(0, len(cols.x)-1, min(65, len(cols.x))).astype(int)
    near, far = factors(cols.x[sample], coef)
    d0 = np.median(cols.wall[sample] / near, axis=1)
    gap = np.median(cols.top[sample] / far, axis=1)
    dq = (cols.wall[sample] - d0[:, None] * near) / max(.055, cols.s.sigma)
    dv = cols.s.f * (cols.top[sample] - gap[:, None] * far) / 1.5
    loss = np.log1p(dq*dq + dv*dv).mean(1)
    ok = ((gap > 0.) & (gap < d0 * cols.s.h/cols.s.fb) &
          (np.maximum(coef[2], coef[3]).ravel() <= 2.))
    need(np.any(ok), 'no_roof_above_ground')
    k = np.argmin(np.where(ok, loss, np.inf))
    initial = np.array([u.flat[k], angle.flat[k], d0[k], gap[k]])
    need(inside(initial, cols), 'unresolved_start')
    return initial


def residuals(p, cols):
    d0, gap = p[2:]
    coeff = params(p, cols.ends)
    near, far = factors(cols.x, coeff)
    front, _ = factors(cols.u, coeff)
    # Correlated samples share image columns. Avoid giving a tall wall
    # hundreds of independent votes in comparison with a single silhouette.
    sigma = max(.026, cols.s.sigma)
    cloud = np.minimum(d0*front, d0*cols.v / gap) - cols.d
    return np.concatenate(((d0*near - cols.wall)/sigma,
                           (gap*far - cols.top)*cols.s.f,
                           cloud/sigma))


def refine(cols):
    p = initialize(cols)
    nx = len(cols.x)
    weights = np.r_[np.ones(2*nx), np.full(len(cols.u), 2.*nx / len(cols.u))]
    steps = np.diag([.15/cols.s.f, .0003, .005, .015/cols.s.f])
    def energy(r):
        return float(weights @ np.log1p(.25*r*r))
    damping = 1.e-3
    r = residuals(p, cols)
    for _ in range(14):
        j = np.stack([residuals(p+s, cols) - residuals(p-s, cols) for s in steps], axis=1)*.5
        g = j.T * (weights / (4.+r*r))
        h = g @ j
        delta = -np.linalg.solve(h + np.diag(damping*(np.diag(h)+1e-10)), g @ r)
        if np.linalg.norm(delta) < 1.e-4:
            break
        candidate = p + steps @ delta
        if inside(candidate, cols):
            err = residuals(candidate, cols)
            if energy(err) < energy(r):
                p, r = candidate, err
                damping = max(1.e-6, .25*damping)
                continue
        damping *= 10.
    return p, r


@dataclass(frozen=True)
class Prism:
    box: Pose
    params: np.ndarray
    score: dict

    @classmethod
    def fit(cls, cols):
        p, r = refine(cols)
        u, angle, d0, gap = p
        l, e = cols.ends
        s = cols.s
        c, t, a, b, _, _ = params(p, cols.ends)
        z = s.fb/d0
        height = s.h-z*gap
        axes = np.array([s.n, c*s.right+t*s.ahead, -t*s.right+c*s.ahead])
        dims = np.array([height, a*z, b*z])
        bottom = z * (s.ahead + u*s.right) - s.h*s.n
        box = Pose(bottom + .5*(dims @ axes), axes, dims)
        need(np.all(box.xyz[:, 2] > 0.) and min(dims)>0., 'inverted_solid')
        m = len(cols.x)
        score = dict(columns=m, side_px=float(min(u-l, e-u)*s.f),
                     wall_p75=float(np.percentile(np.abs(r[:m]), 75)),
                     roof_p75=float(np.percentile(np.abs(r[m:2*m]), 75)),
                     q_p75=float(np.percentile(np.abs(r[2*m:]), 75)),
                     min_span_px=float(min(dims)*s.f/z))
        return cls(box, p, score)

    def inspect(self):
        q = self.score
        need(q['min_span_px'] >= 6., 'undersampled')
        need(q['side_px'] >= 3., 'missing_second_wall')
        need(q['wall_p75'] < 3.5 and q['q_p75'] < 4. and q['roof_p75'] < 3.,
             'nonrectangular_profile')
        return self.box
