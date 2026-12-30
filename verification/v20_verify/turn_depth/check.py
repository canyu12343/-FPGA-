"""Win64 entry. Default tests only; --experiment adds one small serial sweep."""
import ctypes as ct
import os
from pathlib import Path
import sys
from time import perf_counter
import unittest


def resources():
    info = (ct.c_ulonglong*13)()
    if not budget.kernel.K32GetPerformanceInfo(info, ct.sizeof(info)):
        raise ct.WinError(ct.get_last_error())
    return info[5]*info[10]/2**30, (info[2]-info[1])*info[10]/2**30


def room(large=True):
    free, commit = resources()
    minimum = (1.90, 5.5) if large else (1.25, 4.)
    if free <= minimum[0] or commit <= minimum[1]:
        raise SystemExit(f"postpone_low_memory physical={free:.2f} commit={commit:.2f} GiB")
    return budget.peak()


def serial():
    global budget
    if os.name != "nt" or ct.sizeof(ct.c_void_p) != 8 or not sys.dont_write_bytecode:
        raise SystemExit("Win64 -B required")
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent/"real_rim"))
    import memory_guard as budget
    budget.LIMIT = 92*budget.MiB
    kernel = budget.kernel = ct.WinDLL("kernel32", use_last_error=True)
    kernel.GetCurrentProcess.restype = kernel.CreateJobObjectW.restype = ct.c_void_p
    proc = budget.this = ct.c_void_p(kernel.GetCurrentProcess())
    job = budget.job = ct.c_void_p(kernel.CreateJobObjectW(None, None))
    cap = budget._Job(flags=0x100, process_limit=budget.LIMIT)
    mask, total = ct.c_size_t(), ct.c_size_t()
    if (not job or not kernel.SetInformationJobObject(job, 9, ct.byref(cap), ct.sizeof(cap))
            or not kernel.AssignProcessToJobObject(job, proc)
            or not kernel.GetProcessAffinityMask(proc, ct.byref(mask), ct.byref(total))
            or not kernel.SetProcessAffinityMask(proc, ct.c_size_t(mask.value & -mask.value))
            or not kernel.SetPriorityClass(proc, 0x40)):
        raise ct.WinError(ct.get_last_error())
    room(False)


if __name__ == "__main__":
    if sys.argv[1:] not in ([], ["--experiment"]):
        raise SystemExit("expected [--experiment]")
    serial()

import numpy as np
import experiment as trial
from solver import solve, Fit
from trajectory import RIGS, STOPS, MATCHED, draw_noise, encode, forward, scene


class Controls(unittest.TestCase):
    def test_exact_both_signs(self):
        x = np.tile([.5, .625, .75, .875, 1.], (3, 1))
        for b in (-.25, 0., .25):
            q = np.rint((16.*x+b)*64).astype("i4")
            f = solve(x, q, offset=True)
            self.assertAlmostEqual(f.slope, 16.)
            self.assertAlmostEqual(f.offset_px, b)
            self.assertAlmostEqual(solve(x, q).offset_px, 0.)

    def test_robust_and_bad_codes(self):
        x = np.tile([.5, .625, .75, .875, 1.], (6, 1))
        q = np.rint((16.*x-.25)*64).astype("i4")
        q[1, 2], q[2, 0] = 0, 6000
        fit = solve(x, q, offset=True)
        self.assertAlmostEqual(fit.slope, 16., delta=.005)
        self.assertAlmostEqual(fit.offset_px, -.25, delta=.005)
        q[0, 0] = 6144
        with self.assertRaisesRegex(ValueError, "bad_observation"):
            solve(x, q)

    def test_unobservable_or_missing(self):
        x = np.full((2, 6), .25)
        q = np.full(x.shape, 768, int)
        self.assertAlmostEqual(solve(x, q).slope, 48.)
        with self.assertRaisesRegex(ValueError, "not_observable"):
            solve(x, q, offset=True)
        q[0] = 0
        with self.assertRaisesRegex(ValueError, "empty_exposure"):
            solve(x, q)

    def test_geometric_forward_and_drift(self):
        self.assertEqual((len(STOPS), STOPS.sum(), MATCHED.sum()), (48, 24, 24))
        box, rig = scene(4), RIGS[0]
        u, v, d, paths = forward(box, rig)
        self.assertEqual(u.shape, (48, 72))
        ideal = paths[0.]*rig.focal*rig.baseline/box.sides[2]
        self.assertLess(abs(ideal-d).max(), 1.e-9)
        self.assertTrue(np.array_equal(paths[0.][:8], paths[.5][:8]))
        self.assertGreater(abs(paths[0.][-1]-paths[.5][-1]).max(), 1.e-6)

    def test_cell_and_sign_pairing(self):
        u = np.array([[4, 5, 6], [4, 5, 6]])
        v = np.array([[8, 8, 9], [8, 8, 9]])
        noise = draw_noise(RIGS[0], u, v, 29)
        self.assertTrue(all((a == a[:, :1]).all() for a in noise))
        self.assertNotEqual(noise[0][0, 0], noise[0][1, 0])
        clear = (noise[0], np.full_like(u, 45), noise[2])
        d = np.full_like(u, 11)
        self.assertTrue((encode(d, clear, .25)-encode(d, clear, -.25) == 32).all())

    def test_volume_and_refusal_denominator(self):
        box, rig = scene(0), RIGS[0]
        a = rig.focal*rig.baseline/box.sides[2]
        truth = trial.score(Fit(a, 0., .1), box, rig, 0., 2.)
        miss = trial.score(None, box, rig, 0., 2.)
        candidate = trial.score(Fit(a/1.01, 0., .1), box, rig, 0., 2.)
        self.assertAlmostEqual(candidate.volume_pct, 3.0301)
        self.assertTrue(candidate.sides_pass and not candidate.five_pass)
        s = trial.summary([dict(A=truth, B=candidate), dict(A=truth, B=miss)], "B", "A")
        self.assertEqual((s["n"], s["refused"], s["loss"]), (2, 1, 2))


def run():
    result = unittest.defaultTestLoader.loadTestsFromTestCase(Controls)
    if not unittest.TextTestRunner(failfast=True).run(result).wasSuccessful():
        raise SystemExit(1)
    print("tests peak", room(False), flush=True)
    if "--experiment" in sys.argv:
        free, commit = resources()
        if free <= 1.90 or commit <= 5.5:
            print("tests only: simulation postponed for RAM", round(free, 2), round(commit, 2))
            return
        begin = perf_counter()
        rows = trial.sweep(room)
        elapsed = perf_counter()-begin
        trial.report(rows)
        print("sweep_s", round(elapsed, 4), "peak", room(False), "numpy", np.__version__)


if __name__ == "__main__":
    run()
