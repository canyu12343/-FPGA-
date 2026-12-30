"""Tiny synthetic controls and a fixed numerical LUT binding check, no images."""
import ctypes as ct
import os
from pathlib import Path
import site
import sys
import unittest


def serial():
    if os.name != "nt" or not sys.dont_write_bytecode or ct.sizeof(ct.c_void_p) != 8:
        raise SystemExit("Win64 and -B required")
    here = Path(__file__).resolve().parent
    sys.path.insert(0, str(here.parent/"real_rim"))
    import memory_guard as guard
    if sys.flags.no_user_site:
        sys.path.append(site.getusersitepackages())
    os.environ["NUMBA_NUM_THREADS"] = os.environ["OPENCV_FOR_THREADS_NUM"] = "1"
    kernel = guard.kernel = ct.WinDLL("kernel32", use_last_error=True)
    values = (ct.c_uint64*13)()
    if not kernel.K32GetPerformanceInfo(values, ct.sizeof(values)):
        raise ct.WinError(ct.get_last_error())
    free = values[5]*values[10]/2**30
    if free <= 1.85:
        raise SystemExit(f"postpone_low_memory physical_GiB={free:.3f}")
    guard.LIMIT = 110*guard.MiB
    kernel.GetCurrentProcess.restype = kernel.CreateJobObjectW.restype = ct.c_void_p
    proc = guard.this = ct.c_void_p(kernel.GetCurrentProcess())
    job = guard.job = ct.c_void_p(kernel.CreateJobObjectW(None, None))
    limits = guard._Job(flags=0x100, process_limit=guard.LIMIT)
    mask, total = ct.c_size_t(), ct.c_size_t()
    if (not job or not kernel.SetInformationJobObject(job, 9, ct.byref(limits), ct.sizeof(limits))
            or not kernel.AssignProcessToJobObject(job, proc)
            or not kernel.GetProcessAffinityMask(proc, ct.byref(mask), ct.byref(total))
            or not kernel.SetProcessAffinityMask(proc, ct.c_size_t(mask.value & -mask.value))
            or not kernel.SetPriorityClass(proc, 0x40)):
        raise ct.WinError(ct.get_last_error())
    import cv2
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    return guard


if __name__ == "__main__":
    budget = serial()

import numpy as np
if __package__:
    from . import grid_rays as gr
else:
    import grid_rays as gr


def synthetic():
    eyes = []
    for eye in (0, 1):
        k = np.array([[600., 0., 320.+1.25*eye], [0., 615., 240.], [0., 0., 1.]])
        eyes.append((k, np.zeros(5), np.eye(3), np.column_stack((k, [-18000.*eye, 0., 0.]))))
    y, x = np.mgrid[:31, :41]
    xy = np.stack((x, y), -1)*256
    nodes = np.concatenate((xy, xy), axis=2).astype("<i2")
    return eyes, nodes


class Controls(unittest.TestCase):
    def test_signed_single_round_and_invalid_raw(self):
        rng = np.random.default_rng(610)
        grid = rng.integers(-130, 10300, size=(31, 41, 2), dtype=np.int16)
        grid[0, 0, :] = [-1, 0]
        grid[0, 1, :] = [-2, 1]
        x = np.array([8, 15, 16, 18, 393, 639])
        y = np.array([0, 1, 15, 33, 452, 479])
        val, valid = gr._q4(grid, x, y)
        self.assertEqual(val[0].tolist(), [-1, 1])
        self.assertFalse(valid[0])
        for i, (a, b) in enumerate(zip(x.tolist(), y.tolist())):
            col, r = divmod(a, 16)
            row, t = divmod(b, 16)
            for k in range(2):
                z = sum(wx*wy*int(grid[row+j, col+h, k])
                        for h, wx in enumerate((16-r, r)) for j, wy in enumerate((16-t, t)))
                self.assertEqual(val[i, k], (z+128)//256)

    def test_identity_broadcast_and_boundaries(self):
        g = gr.GridRays(*synthetic())
        x = np.array([0., 8.625, 16., 638., 638.25, 639., -1., np.nan, np.inf])
        dx, dy, ok = g(x, [[10.5], [478.], [478.5]], 0)
        self.assertEqual(ok.shape, (3, 9))
        self.assertTrue(ok[:2, :4].all() and ok.sum() == 8)
        self.assertTrue((abs(dx[ok])+abs(dy[ok]) < 1.e-10).all())
        self.assertTrue(np.isnan(dx[~ok]).all() and np.isnan(dy[~ok]).all())
        self.assertEqual(g(30, 40, 1)[0].shape, ())
        self.assertEqual(g([], 40, 0)[0].shape, (0,))
        with self.assertRaises(ValueError):
            g(0, 0, -1)

    def test_eye_delta_and_nonzero_cx_offset(self):
        eyes, nodes = synthetic()
        nodes += np.array([2, -3, -1, 2], dtype="<i2")
        g = gr.GridRays(eyes, nodes)
        self.assertAlmostEqual(g.camera["d_cx"], -1.25)
        l, v, ok = g(200., 160., 0)
        r, w, good = g(180.5, 160., 1)
        self.assertTrue(ok and good)
        self.assertAlmostEqual(float(l-r), 3./16.)
        self.assertAlmostEqual(float(v-w), -5./16.)
        physical = 19.5-g.camera["d_cx"]+l-r
        self.assertAlmostEqual(float(physical), 20.9375)
        with self.assertRaisesRegex(ValueError, "different_camera"):
            gr.GridRays(eyes, nodes, dict(g.camera, baseline_mm=31.))

    def test_interpolate_after_rounding(self):
        eyes, nodes = synthetic()
        nodes[:, 1, 0] += 1
        g = gr.GridRays(eyes, nodes)
        x = np.array([7., 7.25, 8.])
        dx, _, ok = g(x, 30., 0)
        self.assertTrue(ok.all())
        self.assertTrue(np.allclose(dx, [0., 1./64., 1./16.], atol=1.e-11, rtol=0.))

    def test_registered_lut_and_fractional_pixel(self):
        g = gr.load()
        self.assertEqual(gr.cv2.getNumThreads(), 1)
        self.assertEqual(g.camera["d_cx"], 0.)
        for eye in (0, 1):
            x = np.array([120., 121., 120., 121., 120.25])
            y = np.array([100., 100., 101., 101., 100.5])
            dx, dy, ok = g(x, y, eye)
            self.assertTrue(ok.all())
            self.assertGreater(float(abs(dx).max()+abs(dy).max()), 1.e-6)
            for shift in (dx, dy):
                self.assertAlmostEqual(shift[-1], shift[:4]@[.375, .125, .375, .125])
            one = g(x[0], y[0], eye)
            self.assertAlmostEqual(float(one[0]), dx[0])
            self.assertAlmostEqual(float(one[1]), dy[0])


if __name__ == "__main__":
    result = unittest.main(exit=False)
    print("peak", budget.peak(), flush=True)
    raise SystemExit(not result.result.wasSuccessful())
