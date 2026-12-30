"""Seven orientations of a single triple. No inter-triple pruning or shared evidence."""
import ctypes as ct
import numpy as np

from .... import field_corner, measure
from ....panels import need
from .. import rim_seed

_DELTAS = np.linspace(-1., 1., 7)*((1.44-.13)/18.)
_CONTACT = np.arange(-8., 8.1, .5)
_PRIOR = np.exp(-.5*(_CONTACT/4.)**2)
_BITS = np.column_stack([(np.arange(8) & i) > 0 for i in (1, 2, 4)])


def orientations(chart, cols, mode, seed):
    """Batch point arithmetic only. Retain scalar trigonometry and 1-D BLAS dots."""
    x, z = cols.x[mode.columns], cols.disparity[mode.columns]
    inside = (x > seed.left+2.) & (x < seed.right-2.)
    x, z = x[inside], z[inside]
    left, right = x < seed.middle, x > seed.middle
    if min(np.count_nonzero(left), np.count_nonzero(right)) < 2:
        return ()
    try:
        angles = seed.angle+_DELTAS
        angles = angles[angles >= .01]
        c = np.array([np.cos(a) for a in angles])[:, None]
        s = np.array([np.sin(a) for a in angles])[:, None]
        f = chart.F
        d1, d2 = c*seed.middle/f+s, c-s*seed.middle/f
        valid = (np.minimum(d1, d2) > .01).ravel()
        c, s, d1, d2, angles = (a[valid] for a in (c, s, d1, d2, angles))
        ratios = np.where(left, (c*x/f+s)/d1, (c-s*x/f)/d2)
        valid = np.min(ratios, axis=1) > 0.
        ratios, angles = ratios[valid], angles[valid]
        if not len(angles):
            return ()
        implied = z/ratios
        peaks = np.median(implied, axis=1)
        for _ in range(2):
            err = ratios*peaks[:, None]-z
            w = 1./(1.+(err/.18)**2)
            peaks = np.array([d@weight for d, weight in zip(implied, w)])/w.sum(1)
        support = np.maximum(0., 1.-(abs(ratios*peaks[:, None]-z)/.43)**2)**2
    except FloatingPointError:
        # The reference isolates a floating point failure to the single
        # orientation that caused it. Never drop the rest of the fan.
        return rim_seed.orientations(chart, cols, mode, seed)
    return [field_corner.Profile(seed.left, seed.middle, seed.right, float(p), a)
            for a, p, mass in zip(angles, peaks, support)
            if min(mass[left].sum(), mass[right].sum()) >= 1.15]


def contours(chart, profile, x):
    # Reuse one exact position for the two contours and the winning cuboid.
    points = profile.position(chart.F, chart.B)
    rear = points.copy()
    rear[1] = rear[0]+rear[2]-rear[1]
    back, front = (chart.F*p[:, 0]/p[:, 1] for p in (rear, points))
    need(np.all(np.diff(back) > 0.), "invalid_upper_profile")
    need(np.all(np.diff(front) > 0.), "invalid_upper_profile")
    return (points, np.interp(x, front, chart.F*chart.B/points[:, 1]),
            np.interp(x, back, chart.F*chart.B/rear[:, 1]))


class Search:
    def __init__(self, chart, scans, strip):
        self.chart, self.scans, self.strip = chart, scans, strip
        # The normal and tangent basis are independent of the fitted height.
        self.floor = field_corner.Chart((chart.n, chart.h), chart.cam)
        self.basis = np.stack((self.floor.u, self.floor.t))

    def boundary(self, rays, seed, height, upper):
        scale = self.chart.B/seed.peak
        if upper:
            radius = min(25., max(8., .25*height/scale))
            offsets = np.arange(-radius, radius+.1, .5)
            prior = np.exp(-.5*(offsets/(.20*height/scale))**2)
        else:
            offsets, prior = _CONTACT, _PRIOR
        level = self.chart.h-(height if upper else 0.)+offsets*scale
        if (level.shape != prior.shape or level.dtype != np.float64 or prior.dtype != np.float64
                or not level.flags.c_contiguous or not prior.flags.c_contiguous):
            raise RuntimeError("rim_strip_layout")
        score = ct.c_double()
        choice = self.strip(*self.scans.stereo, *(a.ctypes.data for a in rays),
                            level.ctypes.data, prior.ctypes.data, len(level), int(upper),
                            self.chart.B, ct.byref(score))
        if choice == -2:
            need(False, "chart_behind_camera")
        if not 0 <= choice < len(level):
            raise RuntimeError("rim_strip_projection")
        return np.float64(score.value), float(level[choice])

    def box(self, points, foot, height):
        need(foot > 0., "invalid_floor")
        left, center, right = points@self.basis-foot*self.floor.n
        axes = np.stack([height*self.floor.n, left-center, right-center])
        need(height > 0., "negative_height")
        corners = center+_BITS@axes
        dims = np.linalg.norm(axes, axis=1)[[1, 2, 0]]
        return measure.geometry(dims, corners, self.floor.cam)

    def best(self, columns, mode, merit, profile, height, checkpoint):
        x = np.linspace(profile.left, profile.right, 62)[3:-3]
        best = None
        for seed in orientations(self.chart, columns, mode, profile):
            checkpoint("rim_angle")
            try:
                points, front, back = contours(self.chart, seed, x)
                rays = x, front, back
                if any(a.shape != (56,) or a.dtype != np.float64 or not a.flags.c_contiguous
                       for a in rays):
                    raise RuntimeError("rim_ray_layout")
                foot, y0 = self.boundary(rays, seed, height, False)
                if foot <= .18 or (best is not None and merit*(foot*1.16**2) < best[0]):
                    continue
                roof, y1 = self.boundary(rays, seed, height, True)
                if not min(roof, foot) > .18:
                    continue
                if best is not None and merit*(roof*foot*1.16**2) < best[0]:
                    continue
                box = self.box(points, y0, y0-y1)
                outline = self.scans.outline(box)
                score = merit*(roof*foot*(.15+outline["score"])**2)
                if best is None or score > best[0]:
                    best = score, seed, box, outline
            except measure.NUMERIC:
                continue
        return best
