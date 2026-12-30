"""One nomination's native column and contour scans on the current VGA burst."""
import cv2
import numpy as np

from .... import field_edges
from ....joint import lines, uprights
from ....optics import native
from ....panels import need
from ....v19 import cold_kernel

_HEIGHT, _WIDTH = 720, 384
_EXTENT = np.ones((9, 1), "u1")
_BLUR = cv2.getGaussianKernel(15, 3.1, cv2.CV_32F)
_PEAK = np.ones((13, 1), "u1")
_ALPHA = np.linspace(.035, .965, 35)
_EDGES = {k: np.array([(2, 0), (2, 3), (4, 0), (4, 5), (3, k), (5, k), (0, 1)], "i8")
          for k in (1, 7)}
_OFFSET = np.arange(-3., 3.1, .5)
_PRIOR = np.minimum(1., np.arange(256)[:, None]/19.)*np.exp(
    -.5*((_OFFSET[:-5]+_OFFSET[5:])*.5)**2)


def _band(acc, lower, upper, first):
    # All filters are vertical. Keep the original row width, absolute footprint
    # and reduction order. A nonzero peak reaches 7 rows, its maximum another 6.
    density = cv2.boxFilter(acc, -1, (1, 9), normalize=False)
    low, high = cv2.erode(lower, _EXTENT), cv2.dilate(upper, _EXTENT)
    height = np.arange(first, first+len(acc))[:, None]
    solid = ((low < np.minimum(55., .35*height+5.))
             & (high-low > np.maximum(12., .22*high)) & (density > 9.)
             & (high > .15*height) & (low < .65*high))
    mass = cv2.sepFilter2D(acc*solid, -1, np.ones(1, "f"), _BLUR)
    hot = (mass == cv2.dilate(mass, _PEAK)) & (mass > 1.45)
    hot[:5] = hot[-5:] = False
    y, x = np.nonzero(hot)
    rows = y[:, None]+np.arange(-4, 5)
    votes = acc[rows, x[:, None]]
    total = votes.sum(1)
    foot = (votes*(rows+first)).sum(1)/np.maximum(total, 1.)+.5
    return (x-_WIDTH//2)*3.+1.5, foot, total, high[y, x]


def accumulate(chart, q, mask):
    """Every eligible Q6 point votes before cropping the empty filter margins."""
    y, x = np.nonzero(mask & (q > 0) & (q < 96*64))
    need(len(x) >= 100, "no_strong_pixels")
    # The rim helper uses this large ray array once. Avoid retaining a copy
    # in the cache normally shared by a serial wall and lid nomination.
    u, v, d = native.Chart.chart(chart, np.column_stack((x, y)), q[y, x]/64.)
    base = d*chart.h/chart.B
    rise = base-v
    col = np.floor(u/3.).astype(int)+_WIDTH//2
    row = np.floor(base).astype(int)
    keep = ((col > 0) & (col < _WIDTH-1) & (row >= 6) & (row < _HEIGHT-6)
            & (rise > 7.) & (rise < 1.5*base) & (d > 3.8))
    need(keep.sum() >= 100, "no_elevated_stack")
    used = row[keep]
    stack = chart.cold_stack(used*_WIDTH+col[keep], rise[keep], _HEIGHT, _WIDTH)
    first = max(0, int(used.min())-20)
    stop = min(_HEIGHT, int(used.max())+21)
    strips = (a.reshape(_HEIGHT, _WIDTH)[first:stop] for a in stack)
    x, foot, count, high = _band(*strips, first)
    disparity = foot*chart.B/chart.h
    height = high*chart.B/disparity
    accept = (disparity > 4.3) & (height > 0.) & (height < 1.5*chart.h) & (count >= 8)
    return uprights.Columns(*(a[accept] for a in (x, foot, disparity, count, height)))


class Scans:
    """Pointers below are scoped to one immutable ordered pair of source images."""
    def __init__(self, lib, chart, eyes):
        self.lib, self.eyes = lib, eyes
        self.model = cold_kernel._model(chart, eyes)
        self.stereo = tuple(a.ctypes.data for a in (self.model, *eyes))
        self.cam = chart.cam
        self.camera = np.array([self.cam[k] for k in ("fx", "fy", "cx", "cy", "baseline_mm", "d_cx")],
                               dtype=np.float64)
        if self.camera.shape != (6,) or not np.isfinite(self.camera).all():
            raise RuntimeError("rim_camera_layout")
        self.maps = np.empty((2, 7*35, 13, 2), "f")
        self.signal = np.empty((2, 7*35, 13), "u1")
        self.energy = np.empty((7, 35))

    def scores(self, chart, cols, mode):
        x0, x1 = mode.span
        pad = max(12., .20*(x1-x0))
        x = np.arange(np.floor(x0-pad)-3, np.ceil(x1+pad)+3, .5)
        ids, d = mode.columns, mode.disparity
        z = np.interp(x, cols.x[ids], np.clip(cols.disparity[ids], d*.85, d*1.15))
        z = cv2.GaussianBlur(z[None], (41, 1), 6.)[0]
        reach = min(6, int(np.ceil(.15*d)))
        level = chart.h-mode.height*np.linspace(.10, .90, 51)
        need(4 < len(x) < 32767, "invalid_probe")
        if (level.shape != (51,) or x.ndim != 1 or z.shape != x.shape or
                any(a.dtype != np.float64 or not a.flags.c_contiguous for a in (x, z, level))):
            raise RuntimeError("rim_column_layout")
        value = np.zeros(len(x)-4)
        rc = self.lib.rim_transitions(*self.stereo, x.ctypes.data, z.ctypes.data, level.ctypes.data,
                                      chart.B, len(x), reach, value.ctypes.data)
        if rc == 2:
            need(False, "chart_behind_camera")
        if rc:
            raise RuntimeError("rim_projection_model")
        return x[2:-2], value, pad

    def peaks(self, chart, cols, mode):
        x, values, pad = self.scores(chart, cols, mode)
        x0, x1 = mode.span
        peaks = []
        for cap, region in ((3, abs(x-x0) <= pad), (6, abs(x-x1) <= pad), (12, (x > x0) & (x < x1))):
            for pos, strength in field_edges.peak_list(values, x, region & (values > .06), 1.5, 12):
                if all(abs(pos-old[0]) > 2. for old in peaks):
                    peaks.append((pos, strength))
                if len(peaks) >= cap:
                    break
        return peaks

    def outline(self, box):
        c = np.ascontiguousarray(box["corners"], dtype=np.float64)
        if c.shape != (8, 3):
            raise RuntimeError("rim_corner_layout")
        views = lines.facing(c, self.cam)
        need(views[0, 1:].all(), "inside_horizontal_width")
        edges = _EDGES[7 if views[1, 0] else 1]
        uv = lines.projection(c, self.cam)
        direction = uv[:, edges[:, 1]]-uv[:, edges[:, 0]]
        length = np.linalg.norm(direction, axis=2)
        need(length.min() > 6., "indistinguishable_outline")
        normals = np.ascontiguousarray(direction[..., [1, 0]]*[1., -1.]/length[..., None])
        if normals.shape != (2, 7, 2) or normals.dtype != np.float64:
            raise RuntimeError("rim_normal_layout")
        if self.lib.rim_grid(*(a.ctypes.data for a in (c, edges, self.camera, _ALPHA, normals, self.maps))):
            raise RuntimeError("rim_grid_layout")
        for eye, image in enumerate(self.eyes):
            cv2.remap(image, self.maps[eye], None, cv2.INTER_LINEAR, dst=self.signal[eye],
                      borderMode=cv2.BORDER_REPLICATE)
        if self.lib.rim_energy(self.signal.ctypes.data, _PRIOR.ctypes.data, self.energy.ctypes.data):
            raise RuntimeError("rim_energy_layout")
        mean, tip = self.energy.mean(1), self.energy[:, :10].mean(1)
        sides = mean[[1, 3]]
        cap = np.maximum(tip[[0, 2]], tip[4:6])
        base = np.minimum(mean[[0, 2]], mean[4:6])
        area = .65*mean[:6].mean()+.35*min(cap.min(), sides.min())
        return dict(mean=mean.tolist(), tips=tip.tolist(), corner=float(min(cap)),
                    boundary=float(min(sides)), short_arc=float(min(base)),
                    fold=float(mean[-1]), score=float(area))
