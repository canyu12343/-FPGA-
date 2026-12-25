"""Orthogonal upright faces measured in a gravity-aligned ray chart.

Project each *native* left pixel onto a virtual image whose horizontal
axis is parallel to the ground. A vertical plane then has an affine
inverse depth as a function of column. At a visible outside corner the
two lines meet. No roof samples, box template or nominal pose are used.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from scipy.optimize import least_squares

from udp_contest_v9 import reliable
from . import panels, measure
from .panels import need


class Chart:
    """Metric observations remain in the calibrated left-camera frame."""
    def __init__(self, table, cam):
        self.cam = dict(cam)
        self.n, self.h = np.asarray(table[0], float), float(table[1])
        self.F, self.B = cam["fx"], cam["baseline_mm"]
        need(self.n.shape == (3,) and self.h > 0. and self.B > 0. and
             self.F > 0. and cam["fy"] > 0. and self.n[1] < 0. and
             np.isclose(np.linalg.norm(self.n), 1.), "invalid_floor")
        self.u, self.t = panels.tangent(self.n).T

    def project(self, x, y, a, eye):
        """Chart coordinates in px, horizontal inverse range a = f B / (P · t)."""
        x, y, a = np.broadcast_arrays(x, y, a)
        ray = x[..., None]*self.u - y[..., None]*self.n + self.F*self.t
        ray[..., 0] -= eye*a
        need(np.all(ray[..., 2] > 0.), "chart_behind_camera")
        cy, fy = self.cam["cy"], self.cam["fy"]
        cx = self.cam["cx"] - eye*self.cam["d_cx"]
        return ray[..., :2]/ray[..., 2:]*[self.F, fy] + [cx, cy]

    def sample(self, image, x, y, a, eye):
        points = self.project(x, y, a, eye)
        uv = points.reshape(-1, 2).astype("f")
        h, w = image.shape
        # cv2.remap expects a grid. A flat vector of rays is still valid.
        coords = points.astype("f") if points.ndim == 3 else uv[:, None]
        need(0 < min(coords.shape[:2]) and max(coords.shape[:2]) < 32767, "invalid_probe")
        result = cv2.remap(image, coords, None, cv2.INTER_LINEAR)
        valid = ((uv > 1.) & (uv < [w-2., h-2.])).all(1).reshape(points.shape[:-1])
        return result.reshape(valid.shape).astype(float), valid

    def chart(self, pixels, disparity):
        rays = panels.rays(pixels, self.cam)
        depth = rays@self.t
        need(np.min(depth) > .1, "near_horizon_singularity")
        return ((rays@self.u)*self.F/depth, -(rays@self.n)*self.F/depth,
                (disparity-self.cam["d_cx"])/depth)

    def box(self, profile, height):
        # Bottom vertices are left, common, right in observer order.
        points = profile.position(self.F, self.B)@np.stack((self.u, self.t)) - self.h*self.n
        l, c, r = points
        axes = np.stack([height*self.n, l-c, r-c])
        need(height > 0., "negative_height")
        corners = c + np.column_stack([(np.arange(8) & i) > 0 for i in (1, 2, 4)])@axes
        dims = np.linalg.norm(axes, axis=1)[[1, 2, 0]]
        return measure.geometry(dims, corners, self.cam)


def inverse(x, middle, peak, angle, f):
    """The two line slopes are coupled by orthogonality in metric space."""
    c, s = np.cos(angle), np.sin(angle)
    den1, den2 = c*middle/f+s, c-s*middle/f
    need(min(den1, den2) > .01, "grazing_corner")
    return peak*np.where(x < middle, (c*x/f+s)/den1, (c-s*x/f)/den2)


@dataclass(frozen=True)
class Profile:
    left: float
    middle: float
    right: float
    peak: float
    angle: float

    @property
    def edges(self):
        return np.array([self.left, self.middle, self.right])

    def at(self, x, f):
        return inverse(x, self.middle, self.peak, self.angle, f)

    def position(self, f, baseline):
        x = self.edges
        a = self.at(x, f)
        need(np.all(np.diff(x) > 0.) and min(a) > 0., "crossed_sides")
        z = f*baseline/a
        return np.column_stack([x*z/f, z])


@dataclass(frozen=True)
class Cloud:
    x: np.ndarray
    y: np.ndarray
    a: np.ndarray
    rise: np.ndarray

    def select(self, valid):
        return Cloud(self.x[valid], self.y[valid], self.a[valid], self.rise[valid])


def observed(frames):
    """Select a measured order statistic supported in both four-frame halves."""
    need(len(frames) == 8, "eight_native_frames_required")
    q = np.stack([a["disp_q"] for a in frames])
    c = np.stack([a["conf"] for a in frames])
    good = reliable(q, c) & ((c & 192) == 192)
    count = good.sum(0)
    ranked = np.sort(np.where(good, q, np.uint16(65535)), axis=0)
    median = np.take_along_axis(ranked, (count//2)[None], axis=0)[0]
    agree = good & (np.abs(q.astype("i")-median.astype("i")) <= 24)
    supported = (agree.sum(0) >= 3) & agree[:4].any(0) & agree[4:].any(0)
    return median, supported


def changed_groups(x, y, d, labels, mask, total, reference, transform):
    """Use measured occlusion as a veto, without resampling either depth map.

    Only compare at the nearest original reference pixel. A changed shadow
    or exposure has no reason to move a cluster measurably closer. Neither
    the old disparity nor an interpolated disparity enters the fit.
    """
    old, stable = reference
    xy = (np.column_stack([x, y])-transform[:, 2])@transform[:, :2]
    u, v = np.rint(xy).astype(int).T
    h, w = old.shape
    valid = mask & (u >= 0) & (u < w) & (v >= 0) & (v < h)
    u, v = u.clip(0, w-1), v.clip(0, h-1)
    ok = valid & stable[v, u]
    prior = old[v, u]/64.
    closer = d-prior > np.maximum(.5, .03*prior)
    n = np.bincount(labels[mask], minlength=total)
    samples = np.bincount(labels[ok], minlength=total)
    votes = np.bincount(labels[ok & closer], minlength=total)
    confirmed = (samples >= np.maximum(12, n*.1)) & (votes >= .58*samples)
    confirmed[0] = False
    return confirmed[labels]


def foreground(chart, frames, data, lights, overlap, reference, transform):
    """Seed from changed light and elevated hardware points.

    Closing gaps only identifies a region. All inverse depths used in
    fitting remain actual hardware samples from the original pixel.
    """
    q, keep = observed(frames)
    ref, _, _, noise = lights[0]
    changed = np.abs(ref-data[0]) > max(8., 4.5*noise)
    y, x = np.nonzero(keep & changed & overlap)
    need(len(x) >= 100, "no_elevated_change")
    d = q[y, x].astype(float)/64.
    u, v, a = chart.chart(np.column_stack([x, y]), d)
    rise = chart.h*a/chart.B-v
    cloud = Cloud(u, v, a, rise)
    mask = (rise > 7.) & (d-chart.cam["d_cx"] > 0.) & (a > 0.)
    active = np.zeros(q.shape, "u1")
    active[y[mask], x[mask]] = 1
    wet = cv2.morphologyEx(active, cv2.MORPH_CLOSE, np.ones((7, 7), "u1"))
    wet = cv2.morphologyEx(wet, cv2.MORPH_OPEN, np.ones((5, 5), "u1"))
    total, idx, stats, _ = cv2.connectedComponentsWithStats(wet)
    need(total > 1, "no_changed_region")
    labels = idx[y, x]
    mask &= changed_groups(x, y, d, labels, mask, total, reference, transform)
    sizes = np.bincount(labels[mask], minlength=total)
    anchor = int(1+np.argmax(sizes[1:]))
    left, top, width, height, _ = stats[anchor]
    need(sizes[anchor] >= 100 and min(width, height) >= 12, "no_changed_surface")
    main = mask & (labels == anchor)
    level = np.median(a[main])
    nearby = ((x >= left-1.5*height) & (x < left+width+1.5*height) &
              (y >= top-.15*height) & (y < top+1.1*height))
    local = nearby & (np.abs(a-level) < .18*level) & (rise < 1.4*height)
    similar = np.bincount(labels[mask & local], minlength=total)
    close = (sizes >= 20) & (similar > .75*sizes)
    close[0] = False
    other = (sizes > .55*sizes[anchor]) & ~close
    other[[0, anchor]] = False
    need(not other.any(), "ambiguous_changed_regions")
    return cloud.select(main | (mask & close[labels]))


def columns(cloud, strip=3.):
    """Aggregate by column to cap the influence of dense printed patterns."""
    height = float(np.percentile(cloud.rise, 95))
    use = (cloud.rise > .12*height) & (cloud.rise < .88*height)
    x, y, a = (v[use] for v in (cloud.x, cloud.y, cloud.a))
    index = np.floor(x/strip).astype(int)
    groups, rows = np.unique(index), []
    for k in groups:
        hit = index == k
        if hit.sum() < 10 or np.ptp(y[hit]) < .18*height:
            continue
        lo, middle, hi = np.percentile(a[hit], [25, 50, 75])
        if hi-lo > .65:
            continue
        rows.append((x[hit].mean(), middle, max(.05, hi-lo)))
    need(len(rows) >= 12, "too_few_independent_columns")
    return np.array(rows).T, height


def fit(cols, f, edges=None):
    """Fit both inverse-depth lines, optionally fixing measured verticals."""
    x, y, scatter = cols
    if edges is not None:
        left, center, right = edges
        need(min(center-left, right-center) >= 9., "unresolved_side")
        inside = (x > left+2.) & (x < right-2.)
        x, y, scatter = x[inside], y[inside], scatter[inside]
        need(min(np.sum(x < center), np.sum(x >= center)) >= 3, "one_sided_columns")
        starts = [center]
    else:
        left, right = x.min(), x.max()
        starts = [left*.7+right*.3, right*.7+left*.3]
    need(right-left > 24. and len(x) >= 10, "short_side_profile")
    peak = float(np.percentile(y, 90))
    lo = .04-np.arctan2(left, f)
    hi = 1.53-np.arctan2(right, f)
    need(hi > lo and peak > 0., "unobservable_corner")
    weight = 1./np.sqrt(1.+(scatter/.25)**2)

    def residual(t):
        m = t[0] if edges is None else center
        return weight*(inverse(x, m, t[-2], t[-1], f)-y)

    bounds = ([peak*.8, lo], [peak*1.2, hi])
    if edges is None:
        bounds = ([left+3., *bounds[0]], [right-3., *bounds[1]])
    results = []
    for m in starts:
        for fraction in ((.15, .5, .85) if edges is None else (.5,)):
            guess = [peak, lo+fraction*(hi-lo)]
            if edges is None:
                guess.insert(0, m)
            sol = least_squares(residual, guess, bounds=bounds, loss="soft_l1",
                                f_scale=.1, max_nfev=60)
            if sol.success:
                results.append(sol)
    need(results, "native_fit_failed")
    sol = min(results, key=lambda v: v.cost)
    m = sol.x[0] if edges is None else center
    guess = Profile(left, m, right, *sol.x[-2:])
    gap = abs(guess.at(x, f)-y)
    supported = x[gap < .35]
    need(len(supported) >= .65*len(x), "unreliable_wall_depth")
    if edges is None:
        guess = Profile(min(supported), m, max(supported), *sol.x[-2:])
        need(guess.left < m < guess.right, "no_supported_corner")
    return guess, float(np.median(gap))
