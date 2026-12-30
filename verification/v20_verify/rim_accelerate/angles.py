"""Private seven-angle pass with the original per-triple score and cuts."""
import ctypes as ct

import numpy as np

from geometry_v11 import field_corner, measure
from geometry_v11.panels import need
from geometry_v11.v19 import cold_kernel
from geometry_v11.v20.reentry import rim_seed

OFFSETS = np.arange(-8., 8.1, .5)
FOOT = np.exp(-.5*(OFFSETS/4.)**2)
ANGLES = np.linspace(-1., 1., 7)*((1.44-.13)/18.)
BITS = np.column_stack([(np.arange(8) & i) > 0 for i in (1, 2, 4)])


def orientations(chart, cols, mode, seed):
    """Keep individual 1-D dot products, even when evaluating the fan together."""
    ids = mode.columns
    z, x = cols.disparity[ids], cols.x[ids]
    inside = (x > seed.left+2.) & (x < seed.right-2.)
    x, z = x[inside], z[inside]
    left, right = x < seed.middle, x > seed.middle
    if min(np.count_nonzero(left), np.count_nonzero(right)) < 2:
        return ()
    if len(x) > 384 or not np.isfinite(z).all() or not np.isfinite(x).all():
        return rim_seed.orientations(chart, cols, mode, seed)
    try:
        angles = seed.angle+ANGLES
        angles = angles[angles >= .01]
        # Keep scalar trig dispatch. Some vector math libraries differ by one ULP.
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
        inferred = z/ratios
        peaks = np.median(inferred, axis=1)
        for _ in range(2):
            err = ratios*peaks[:, None]-z
            w = 1./(1.+(err/.18)**2)
            peaks = np.array([d@weight for d, weight in zip(inferred, w)])/w.sum(1)
        support = np.maximum(0., 1.-(abs(ratios*peaks[:, None]-z)/.43)**2)**2
        return [field_corner.Profile(seed.left, seed.middle, seed.right, float(p), a)
                for a, p, mass in zip(angles, peaks, support)
                if min(mass[left].sum(), mass[right].sum()) >= 1.15]
    except measure.NUMERIC:
        return rim_seed.orientations(chart, cols, mode, seed)


class Strips:
    """Only lives for one private nomination. No chart or image survives a call."""
    def __init__(self, chart, eyes, kernel, outlines):
        self.kernel = kernel
        self.outlines = outlines
        self._eyes = eyes  # Keep both owners alive for the raw addresses.
        self.model = cold_kernel._model(chart, eyes)
        self.addr = tuple(a.ctypes.data for a in (self.model, *eyes))
        self.floor = field_corner.Chart((chart.n, chart.h), chart.cam)
        self.basis = np.stack((self.floor.u, self.floor.t))

    def scan(self, chart, x, front, back, seed, height, upper):
        scale = chart.B/seed.peak
        if upper:
            radius = min(25., max(8., .25*height/scale))
            offsets = np.arange(-radius, radius+.1, .5)
            prior = np.exp(-.5*(offsets/(.20*height/scale))**2)
        else:
            offsets, prior = OFFSETS, FOOT
        level = chart.h-(height if upper else 0.)+offsets*scale
        score = ct.c_double()
        choice = self.kernel(*self.addr, x.ctypes.data, front.ctypes.data, back.ctypes.data,
                             level.ctypes.data, prior.ctypes.data, len(level), int(upper),
                             chart.B, ct.byref(score))
        if choice == -1:
            raise RuntimeError("invalid projection model")
        need(choice >= 0, "chart_behind_camera")
        return np.float64(score.value), float(level[choice])

    @staticmethod
    def contour(chart, profile, x):
        # Reuse the unchanged profile position for front, back and box.
        points = profile.position(chart.F, chart.B)
        rear = points.copy()
        rear[1] = rear[0]+rear[2]-rear[1]
        back, front = (chart.F*p[:, 0]/p[:, 1] for p in (rear, points))
        need(np.all(np.diff(back) > 0.), "invalid_upper_profile")
        need(np.all(np.diff(front) > 0.), "invalid_upper_profile")
        return (points, np.interp(x, front, chart.F*chart.B/points[:, 1]),
                np.interp(x, back, chart.F*chart.B/rear[:, 1]))

    def box(self, points, y0, height):
        need(y0 > 0., "invalid_floor")
        l, c, r = points@self.basis-y0*self.floor.n
        axes = np.stack([height*self.floor.n, l-c, r-c])
        need(height > 0., "negative_height")
        corners = c+BITS@axes
        dims = np.linalg.norm(axes, axis=1)[[1, 2, 0]]
        return measure.geometry(dims, corners, self.floor.cam)

    def best(self, chart, eyes, columns, mode, merit, profile, height, checkpoint):
        best = None
        x = np.linspace(profile.left, profile.right, 62)[3:-3]
        for seed in orientations(chart, columns, mode, profile):
            checkpoint("rim_angle")
            try:
                points, front, back = self.contour(chart, seed, x)
                foot, y0 = self.scan(chart, x, front, back, seed, height, False)
                if foot <= .18 or (best is not None and merit*(foot*1.16**2) < best[0]):
                    continue
                roof, y1 = self.scan(chart, x, front, back, seed, height, True)
                if not min(roof, foot) > .18:
                    continue
                if best is not None and merit*(roof*foot*1.16**2) < best[0]:
                    continue
                box = self.box(points, y0, y0-y1)
                outline = self.outlines(chart, eyes, box)
                score = merit*(roof*foot*(.15+outline["score"])**2)
                if best is None or score > best[0]:
                    best = score, seed, box, outline
            except measure.NUMERIC:
                continue
        return best
