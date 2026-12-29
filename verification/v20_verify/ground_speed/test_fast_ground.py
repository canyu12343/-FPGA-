"""Synthetic in-memory checks. No installed DLL, board, stored burst, or output."""
from contextlib import ExitStack
import ctypes as ct
from hashlib import sha256
from pathlib import Path
import site
from statistics import median
import sys
from time import perf_counter_ns
from types import SimpleNamespace
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[2]/"software/host_pc")]
if __name__ == "__main__":
    sys.path.insert(0, str(HERE.parent/"real_rim"))
    from memory_guard import MiB, _Job
    # One aggregate 190 MiB job for Python + MinGW + linker, on one CPU.
    kernel = ct.WinDLL("kernel32", use_last_error=True)
    status = (ct.c_uint64*13)()
    if not kernel.K32GetPerformanceInfo(status, ct.sizeof(status)):
        raise ct.WinError()
    if status[5]*status[10] <= 2048*MiB or (status[2]-status[1])*status[10] <= 7168*MiB:
        raise SystemExit("postpone_low_ram")
    kernel.GetCurrentProcess.restype = kernel.CreateJobObjectW.restype = ct.c_void_p
    process = ct.c_void_p(kernel.GetCurrentProcess())
    job = ct.c_void_p(kernel.CreateJobObjectW(None, None))
    info = _Job(flags=0x200, job_limit=190*MiB)
    mask, system = ct.c_size_t(), ct.c_size_t()
    if (not job or not kernel.SetInformationJobObject(job, 9, ct.byref(info), ct.sizeof(info))
            or not kernel.AssignProcessToJobObject(job, process)
            or not kernel.GetProcessAffinityMask(process, ct.byref(mask), ct.byref(system))
            or not kernel.SetProcessAffinityMask(process, ct.c_size_t(mask.value & -mask.value))
            or not kernel.SetPriorityClass(process, 0x40)):
        raise ct.WinError()
if sys.flags.no_user_site and site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())

import cv2
import numpy as np
from geometry_v11.optics import native
from geometry_v11.panels import Rejected
from geometry_v11.v20.reentry import ground
import fast_ground

CAM = dict(width=640, height=480, fx=500., fy=505., cx=319., cy=239.,
           baseline_mm=41., d_cx=.3471)
TIMING = False


def scene(density=.095, split=0.):
    y, x = np.ogrid[:480, :640]
    d = 22. + .5*(x-CAM["cx"])/CAM["fx"] + 15.*(y-CAM["cy"])/CAM["fy"]
    code = np.rint(64.*(d+CAM["d_cx"])).astype("u2")
    med = np.stack([code]*3)
    med[[0, 2]] += round(split*64)
    rng = np.random.default_rng(971)
    pairs = rng.random(med.shape, dtype="f") < density
    med.flags.writeable = pairs.flags.writeable = False
    return SimpleNamespace(med=med, pairs=pairs)


def measure(solver, evidence):
    trace = []
    equations = native.equations

    def checked(rows, plane):
        g, r = equations(rows, plane)
        trace.append((sha256(rows).digest(), plane.tobytes(), g.tobytes(), r.tobytes()))
        return g, r

    with patch.object(native, "equations", checked):
        try:
            chart, stats = solver.fit(evidence, CAM, .1)
        except Rejected as exc:
            return str(exc), trace, None
    return "ok", trace, (stats, tuple(a.tobytes() for a in chart.scan))


class GroundSpeed(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        stack = ExitStack()
        cls.addClassCleanup(stack.close)
        cls.candidate = stack.enter_context(fast_ground.trial())
        # Both fits call the unmodified native.equations. Build its existing
        # CPU implementation privately so native.connect never loads a file.
        library = stack.enter_context(fast_ground._library(native.SOURCE))
        p, n = ct.c_void_p, ct.c_size_t
        library.burst_evidence.argtypes = [p, n]*3
        library.normal_terms.argtypes = [p, n, n, p, n, p, n]
        stack.enter_context(patch.object(native, "LIB", library))

    def same(self, ev, slot=0, cam=CAM):
        a, b = (solver.sample(ev, slot, cam) for solver in (ground, self.candidate))
        for old, new in zip(a[:3], b[:3]):
            self.assertEqual((old.shape, old.dtype), (new.shape, new.dtype))
            self.assertTrue(old.tobytes() == new.tobytes())
        self.assertEqual(a[3].bit_generator.state, b[3].bit_generator.state)
        return b[:3]

    def test_end_to_end(self):
        self.assertIs(self.candidate.fit.func, ground.fit)
        self.assertIs(self.candidate.score, ground.score)
        self.assertIsNot(self.candidate.sample, ground.sample)
        for split, reason in [(0., "ok"), (1.125, "inconsistent_floor")]:
            ev = scene(split=split)
            a, b = (measure(s, ev) for s in (ground, self.candidate))
            self.assertEqual(a[0], reason)
            self.assertGreaterEqual(len(a[1]), 3)
            self.assertEqual(a, b)
            for i in range(3):
                self.same(ev, i)

    def test_eight_generated_frames(self):
        rng = np.random.default_rng(731)
        plane = scene().med[0]
        stable = rng.random(plane.shape, dtype="f") < .09
        frames = np.zeros((8, 480, 640), dtype=native.DTYPE)
        for frame in frames:
            valid = stable | (rng.random(plane.shape, dtype="f") < .13)
            frame["disp_q"] = plane + rng.integers(0, 6, size=plane.shape, dtype="u2")
            frame["conf"][valid] = 0xc2
        ev = native.Evidence(frames)
        for i in range(3):
            self.same(ev, i)
        original = measure(ground, ev)
        self.assertEqual(original[0], "ok")
        self.assertEqual(original, measure(self.candidate, ev))

    def test_ties_and_weight_quorum(self):
        q = np.zeros((1, 480, 640), "u2")
        q[0, :240] = 1000  # excluded upper half
        for i in range(74):
            y, x = 240 + 12*(i//54), 12*(i%54)
            q[0, y, x:x+3] = 1000
            q[0, y+1, x:x+3] = 2000
        q[0, 479, 637:] = 1000
        q[0, 252, 240:243] = [1000, 1001, 1000]  # total just below three
        ev = SimpleNamespace(med=q, pairs=q > 0)
        x, y, d = self.same(ev)
        self.assertEqual((len(x), x[-1], y[-1]), (75, 638., 479.))
        self.assertEqual((x[0], y[0], d[0]), (1., 240., float(np.float32(1000/64.-CAM["d_cx"]))))
        for extra in [True, False]:
            ev.pairs[0, 479, 639] = False
            ev.pairs[0, 252, 240:243] = extra
            ev.pairs[0, 479, 637:639] = extra
            for solver in (ground, self.candidate):
                with self.assertRaisesRegex(Rejected, "^sparse_confirmed_floor$"):
                    solver.sample(ev, 0, CAM)

    def test_strict_range_and_layer_noise(self):
        rng = np.random.default_rng(8212)
        codes = np.array([0, 191, 192, 193, 194, 590, 592, 593, 594, 1290, 1291,
                          2460, 2461, 2462, 2463, 12799, 12800, 12801, 65535], "u2")
        q = rng.choice(codes, size=(1, 480, 640))
        ev = SimpleNamespace(med=q, pairs=rng.random(q.shape, dtype="f") < .68)
        for offset in (0., np.float32(.000001), np.float64(-.000001), .3471):
            self.same(ev, cam=dict(CAM, fx=540., baseline_mm=50., d_cx=offset))
        # A non-VGA or strided input stays on the reference path.
        self.same(SimpleNamespace(med=q[:, :, ::-1], pairs=ev.pairs[:, :, ::-1]))

    def test_native_accounting(self):
        self.candidate.trace.clear()
        ev = scene()
        self.same(ev)
        self.assertEqual(self.candidate.trace, {"ground_backend": "native"})
        self.same(SimpleNamespace(med=ev.med[:, :, ::-1], pairs=ev.pairs[:, :, ::-1]))
        self.same(ev)
        self.assertEqual(self.candidate.trace, {"ground_backend": "reference_layout"})

    def test_random_sparse_dense(self):
        rng = np.random.default_rng(953)
        for density in (.034, .19, 1.):
            q = rng.integers(700, 715, size=(1, 480, 640), dtype="u2")
            self.same(SimpleNamespace(med=q, pairs=rng.random(q.shape, dtype="f") < density))

    def test_timing(self):
        if not TIMING:
            self.skipTest("pass --timing for a short synthetic comparison")
        for density in (.05, .15, .40):
            ev = scene(density)
            times = [[], []]
            for iteration in range(6):
                for i in ((0, 1) if iteration % 2 == 0 else (1, 0)):
                    solver = (ground, self.candidate)[i]
                    start = perf_counter_ns()
                    for slot in (1, 2, 0):
                        solver.sample(ev, slot, CAM)
                    if iteration:
                        times[i].append((perf_counter_ns()-start)*1.e-6)
            print("3 samples at", density, "ms", [round(median(v), 3) for v in times])
            if density == .15:
                timings = [[], []]
                for iteration in range(4):
                    for i in ((0, 1) if iteration % 2 == 0 else (1, 0)):
                        solver = (ground, self.candidate)[i]
                        start = perf_counter_ns()
                        solver.fit(ev, CAM, .1)
                        if iteration:
                            timings[i].append((perf_counter_ns()-start)*1.e-6)
                print("fit at", density, "ms", [round(median(v), 3) for v in timings])


if __name__ == "__main__":
    cv2.setNumThreads(1)
    if "--timing" in sys.argv:
        sys.argv.remove("--timing")
        TIMING = True
    try:
        unittest.main()
    finally:
        if not kernel.QueryInformationJobObject(job, 9, ct.byref(info), ct.sizeof(info), None):
            raise ct.WinError()
        print("NumPy", np.__version__, "total peak MiB", round(info.peak_job/MiB, 2))
