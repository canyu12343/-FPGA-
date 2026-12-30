"""VGA-only helpers. No camera access, global monkeypatch, or retained evidence."""
import ctypes as ct

import cv2
import numpy as np

from geometry_v11 import panels
from geometry_v11.joint import bundle, lines, uprights
from geometry_v11.panels import need
from geometry_v11.v19 import cold_seed, cold_sides


def accumulate(chart, q, mask):
    """Run the same 1-column filters on the occupied rows and their full halo."""
    if (type(chart) is not cold_seed.Nomination or q.shape != (480, 640)
            or q.dtype != np.uint16 or mask.shape != q.shape or mask.dtype != bool):
        return cold_sides.accumulate(chart, q, mask)
    h, w = 720, 384
    v, u = np.nonzero(mask & (q > 0) & (q < 96*64))
    need(len(u) >= 100, "no_strong_pixels")
    x, y, d = chart.chart(np.column_stack([u, v]), q[v, u]/64.)
    base = d*chart.h/chart.B
    rise = base-y
    col = np.floor(x/3.).astype(int)+w//2
    row = np.floor(base).astype(int)
    valid = ((col > 0) & (col < w-1) & (row >= 6) & (row < h-6)
             & (rise > 7.) & (rise < 1.5*base) & (d > 3.8))
    need(valid.sum() >= 100, "no_elevated_stack")
    used = row[valid]
    key = used*w+col[valid]
    acc, lo, hi = chart.cold_stack(key, rise[valid], h, w)
    # mass is zero more than 7 rows from any input. Its local maximum
    # looks a further 6 rows away. Leave 20 rows plus the real image border.
    # The horizontal width and the order of the original convolutions stay fixed.
    start, stop = max(0, int(used.min())-20), min(h, int(used.max())+21)
    window = slice(start, stop)
    acc = acc[window]
    den = cv2.boxFilter(acc, -1, (1, 9), normalize=False)
    low = cv2.erode(lo.reshape(h, w)[window], np.ones((9, 1), "u1"))
    high = cv2.dilate(hi.reshape(h, w)[window], np.ones((9, 1), "u1"))
    footprint = np.arange(start, stop)[:, None]
    solid = ((low < np.minimum(55., .35*footprint+5.))
             & (high-low > np.maximum(12., .22*high)) & (den > 9.)
             & (high > .15*footprint) & (low < .65*high))
    kernel = cv2.getGaussianKernel(15, 3.1, cv2.CV_32F)
    mass = cv2.sepFilter2D(acc*solid, -1, np.ones(1, "f"), kernel)
    hot = (mass == cv2.dilate(mass, np.ones((13, 1), "u1"))) & (mass > 1.45)
    hot[:5] = hot[-5:] = False
    cy, cx = np.nonzero(hot)
    yy = cy[:, None]+np.arange(-4, 5)
    weight = acc[yy, cx[:, None]]
    count = weight.sum(1)
    foot = (weight*(yy+start)).sum(1)/np.maximum(count, 1.)+.5
    disp = foot*chart.B/chart.h
    height = high[cy, cx]*chart.B/disp
    select = (disp > 4.3) & (height > 0.) & (height < 1.5*chart.h) & (count >= 8)
    return uprights.Columns(*[a[select] for a in ((cx-w//2)*3.+1.5, foot, disp, count, height)])


class Tiles:
    def __init__(self, lib):
        p, i = ct.c_void_p, ct.c_int
        self.select = lib.tile_order
        self.select.argtypes = [p]*4+[i, p, i]
        self.select.restype = i

    def subset(self, x, y, residual, good):
        arrays = x, y, residual, good
        if (any(type(a) is not np.ndarray or a.ndim != 1 or a.shape != x.shape
                or a.dtype != dtype or not a.flags.c_contiguous or not a.flags.aligned
                for a, dtype in zip(arrays, (np.int64, np.int64, np.float64, np.bool_)))
                or not 0 < len(x) <= 640*480):
            raise RuntimeError("unexpected_tile_input")
        result = np.empty(min(len(x)//3, 92*69), np.int64)
        n = self.select(*(a.ctypes.data for a in arrays), len(x), result.ctypes.data, len(result))
        if not 0 <= n <= len(result):
            raise RuntimeError("unexpected_tile_layout")
        return result[:n]

    def observations(self, cam, vertices, q, valid):
        """Mirror bundle.quantized_observations, replacing only the global sort."""
        if (q.shape != (480, 640) or q.dtype != np.uint16
                or valid.shape != q.shape or valid.dtype != bool):
            return bundle.quantized_observations(cam, vertices, q, valid)
        fb = cam["fx"]*cam["baseline_mm"]
        normals, _ = lines.basis(vertices)
        front = lines.facing(vertices, cam)
        indices = np.where(front[1], lines.BITS, 0)
        xy = panels.project(vertices, cam)
        samples = []
        counts = np.zeros(3, int)
        for k, b in enumerate(lines.BITS):
            if not front[:, k].any():
                continue
            p = indices[k]
            s, t = lines.BITS[lines.BITS != b]
            quad = xy[p+np.array([0, s, s+t, t])]
            x0, y0 = np.maximum(0, np.floor(quad.min(0)).astype(int)-2)
            x1, y1 = np.minimum(q.shape[::-1], np.ceil(quad.max(0)).astype(int)+3)
            if min(x1-x0, y1-y0) < 12:
                continue
            window = np.zeros((y1-y0, x1-x0), "u1")
            cv2.fillConvexPoly(window, np.rint((quad-[x0, y0])*32).astype("i"), 1, shift=5)
            margin = cv2.distanceTransform(window, cv2.DIST_L2, 5)
            largest = margin.max()
            if largest <= 5.5:
                continue
            y, x = np.nonzero((margin >= min(9., max(5., .56*largest))) & valid[y0:y1, x0:x1])
            x, y = x+x0, y+y0
            if len(x) < 16:
                continue
            orient = normals[k]
            dist = orient@vertices[p]
            if abs(dist) < 1.:
                continue
            ray = panels.rays(np.c_[x, y], cam)
            measured = q[y, x].astype(np.float64)/64.-cam["d_cx"]
            plane = fb*orient/dist
            residual = measured-ray@plane
            good = (abs(residual) < 1.) & (measured > 0.)
            if good.sum() < max(16, .42*len(x)):
                continue
            errors = residual[good]
            sigma = np.clip(1.4826*np.median(abs(errors-np.median(errors))), .08, .45)
            subset = self.subset(x, y, residual, good)
            if len(subset) < 3:
                continue
            counts[k] = len(subset)
            incidence = np.median(abs(ray[subset]@orient))
            weight = np.sqrt(min(1., 42./len(subset))*min(1., incidence/.45))
            weight /= np.hypot(.07, sigma*.65)
            samples.append(np.c_[ray[subset], np.full(len(subset), k),
                                 measured[subset], np.full(len(subset), weight)])
        need(samples, "unsupported_volume")
        points = np.vstack(samples)
        return bundle.Interior(indices, points[:, :4], points[:, 4], points[:, 5], tuple(map(int, counts)))
