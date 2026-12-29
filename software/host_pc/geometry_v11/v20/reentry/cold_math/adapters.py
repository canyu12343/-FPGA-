"""Per-nomination adapters. The caller owns the solver and the camera data."""
import ctypes as ct

import cv2
import numpy as np

from ....optics import anchor, projective as geo
from ....panels import need
from ....v19 import cold_kernel, cold_seed, cold_sides


class Rows(anchor.Linearization):
    """Use all original optical strokes, tile rays, priors and optimizer calls."""

    def __init__(self, kernel, *args, **kwargs):
        super().__init__(*args, **kwargs)
        cam, e, p, loc = self.cam, self.edges, self.points, self.local
        n, m = len(e.edges), len(p.code)
        model = np.array([cam["fx"], cam["fy"], cam["cx"], cam["cy"], cam["d_cx"],
                          cam["baseline_mm"], *p.index, *(loc.chart.n*loc.relation),
                          .10*loc.width], dtype=float)
        edges = np.column_stack((e.edges, e.target[0], e.target[1], e.spread))
        rays = np.column_stack((p.ray, p.code, p.inverse_sigma))
        self._fixed = [np.ascontiguousarray(a, dtype=float) for a in (model, edges, rays)]
        if [a.shape for a in self._fixed] != [(13,), (n, 7), (m, 6)]:
            raise RuntimeError("unexpected_geometry")
        self._work = np.zeros(9+24+216+27+3+9)
        self.axes = self._work[:9].reshape(3, 3)
        self.pts = self._work[9:33].reshape(8, 3)
        self.jac = self._work[33:249].reshape(8, 3, 9)
        self.dv = self._work[249:276].reshape(3, 3, 3)
        self.jac[:, :, :2] = np.eye(3)[:, :2]*loc.scale
        self.jac[:, :, 2] = loc.center*(loc.delta/loc.center[2])
        self.span = max(3., .007*loc.center[2])
        self.prior = np.zeros((13, 9))
        self.prior[4, 2] = 1./.22
        self.prior[5:7, :2] = np.eye(2)/3.
        self.prior[7:10, 3:6] = np.eye(3)/(.10*loc.width)
        self.prior[10:, 6:] = np.eye(3)/5.
        addr = [a.ctypes.data for a in self._fixed]
        self._args = addr[0], addr[1], n, addr[2], m, self._work.ctypes.data
        self._kernel = kernel
        self._size = 2*n+m+13

    def value(self, x):
        if x.shape != (9,) or x.dtype != np.float64:
            raise RuntimeError("invalid_solver_vector")
        if self.last is not None and np.array_equal(x, self.last):
            return self.pair
        loc = self.local
        matrix, diff = cv2.Rodrigues(x[3:6]*loc.rad)
        self.dv[:] = np.einsum("ij,kaj->iak", loc.axes, diff.reshape(3, 3, 3)*loc.rad)
        self.axes[:] = loc.axes@matrix.T
        length = loc.sizes+loc.scale*x[6:]
        center = loc.center*(1.+loc.delta*x[2]/loc.center[2])+np.array([*x[:2], 0.])*loc.scale
        self.pts[:] = center + (geo.BITS*length)@self.axes
        self.jac[:, :, 3:6] = np.einsum("ki,iaj->kaj", geo.BITS*length, self.dv)
        self.jac[:, :, 6:] = loc.scale*self.axes.T*geo.BITS[:, None, :]
        value = np.empty(self._size)
        jac = np.empty((self._size, 9))
        vec = self.pts[1]-self.pts[0]
        self._work[276:279] = vec/np.linalg.norm(vec)
        self._work[279:] = x
        value[-10] = (np.dot(self.pts[::2].mean(0), loc.chart.n)+loc.chart.h)/self.span
        jac[-13:] = self.prior
        jac[-10] = loc.chart.n@self.jac[::2].mean(0)/self.span
        rc = self._kernel(*self._args, value.ctypes.data, jac.ctypes.data)
        if rc == 1:
            raise RuntimeError("row_layout")
        need(rc == 0, "degenerate_face")
        self.last = x.copy()
        self.pair = value, jac
        return self.pair


def _check_reduction():
    """Fail closed on a NumPy build with different contraction lanes."""
    # Deliberate cancellation distinguishes x+z+y from x+y+z and y+z+x.
    large = 2.**55
    a = np.array([[large, 1., -large], [1., large, -large], [large, -large, 1.]])
    b = np.ones_like(a)
    transposed = np.einsum("ij,kaj->iak", np.eye(3), np.ones((3, 3, 3)))
    result = np.einsum("ij,ijk->ik", a, transposed)
    strided = np.einsum("ij,ijk->ik", a, np.ones((3, 3, 9)))
    if (not np.array_equal(np.einsum("ij,ij->i", a, b), [1., 0., 0.])
            or not (result.T == [1., 0., 0.]).all()
            or not (strided.T == [0., 0., 1.]).all()):
        raise RuntimeError("unverified_numpy_reduction")


def _scan(kernel, chart, eyes, profile, height, upper):
    # The production dispatcher installs this bound method only on Nomination.
    if (type(chart) is not cold_seed.Nomination or "cold_delta" in vars(chart)
            or not np.isfinite(height) or height <= 0. or profile.peak <= 0.):
        return cold_sides.reference_boundary(chart, eyes, profile, height, upper)
    x = np.linspace(profile.left, profile.right, 62)[3:-3]
    scale = chart.B/profile.peak
    level = chart.h-(height if upper else 0.)
    radius = min(25., max(8., .25*height/scale)) if upper else 8.
    offsets = np.arange(-radius, radius+.1, .5)
    y_mm = level+offsets*scale
    back, front = chart.cold_rims(profile, x)
    model = cold_kernel._model(chart, eyes)
    scale_px = .20*height/scale if upper else 4.
    prior = np.exp(-.5*(offsets/scale_px)**2)
    if (front.shape != (56,) or back.shape != (56,) or
            any(a.dtype != np.float64 or not a.flags.c_contiguous for a in (x, back, front, y_mm, prior))):
        return cold_sides.reference_boundary(chart, eyes, profile, height, upper)
    score = ct.c_double()
    choice = kernel(*(arr.ctypes.data for arr in (model, *eyes, x, front, back, y_mm, prior)),
                    len(prior), int(upper), chart.B, ct.byref(score))
    if choice == -1:
        raise RuntimeError("invalid projection model")
    need(choice >= 0, "chart_behind_camera")
    return np.float64(score.value), float(y_mm[choice])
