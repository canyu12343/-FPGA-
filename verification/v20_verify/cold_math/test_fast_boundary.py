"""Generated grayscale strips and strict comparisons against the original projector."""
from contextlib import nullcontext
import ctypes as ct
from pathlib import Path
from statistics import median
import site
import sys
from time import perf_counter_ns
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/"real_rim"), str(HERE.parents[2]/"software/host_pc")]
if __name__ == "__main__":
    import memory_guard
    memory_guard.LIMIT = 240*memory_guard.MiB
    memory_guard.restrict()
    if sys.flags.no_user_site:
        sys.path.append(site.getusersitepackages())

import numpy as np
import cv2
if __name__ == "__main__":
    cv2.setNumThreads(1)

from geometry_v11 import field_corner
from geometry_v11.optics import native
from geometry_v11.v19 import cold_kernel, cold_seed, cold_sides
import fast_boundary


def examples():
    rng = np.random.default_rng(7780)
    cam = dict(fx=611.7, fy=606., cx=320.1, cy=240.25, baseline_mm=29.9, d_cx=-.12)
    shape = (480, 640)
    blank = np.zeros(shape, "u1")
    noise = tuple(rng.integers(0, 255, shape, "u1") for _ in range(2))
    step = blank.copy()
    step[194:296] = 217
    pattern = (np.arange(480)[:, None]*13 + np.arange(640)*5).astype("u1")
    for tilt in (.0, .23):
        chart = cold_seed.Nomination(native.Chart(([0., -np.cos(tilt), np.sin(tilt)], 115.), cam))
        for eyes in ((blank, blank), noise, (step, step), (pattern, np.roll(pattern, -16, axis=1))):
            for height in (61., 109.3, 191.7, 210.):
                left, peak, angle = rng.uniform([-100., 9., .55], [-50., 23., .92])
                p = field_corner.Profile(left, .35, 77., peak, angle)
                for upper in (True, False):
                    yield chart, eyes, p, height, upper


def reference(candidate):
    # Test both calls with the exact same source and compiler flags. No
    # access to any installed DLL, station, camera or archival image.
    lib = candidate.library
    ptr = [ct.c_void_p, ct.c_size_t]
    lib.stereo_delta.argtypes = ptr*6+[ct.c_double, ct.c_size_t]+ptr
    lib.stereo_delta.restype = ct.c_int
    return patch.object(cold_kernel, "library", lambda: lib)


class TestBoundary(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        trial = fast_boundary.trial()
        cls.candidate = staticmethod(trial.__enter__())
        cls.addClassCleanup(trial.__exit__, None, None, None)
        source = reference(cls.candidate)
        source.start()
        cls.addClassCleanup(source.stop)

    def test_exact_boundaries(self):
        for args in examples():
            old = cold_sides.boundary(*args)
            with self.candidate():
                new = cold_sides.boundary(*args)
            self.assertEqual(tuple(map(type, new)), tuple(map(type, old)))
            self.assertEqual(np.asarray(new).tobytes(), np.asarray(old).tobytes(), (new, old))

    def test_behind_camera(self):
        args = next(examples())
        for spec in args[0].scan:
            spec[8] = -10.
        for ctx in (nullcontext(), self.candidate()):
            with ctx, self.assertRaisesRegex(ValueError, "chart_behind_camera"):
                cold_sides.boundary(*args)


def timing():
    rows = list(examples())
    times = [[], []]
    with fast_boundary.trial() as candidate, reference(candidate):
        for i in range(3):
            for path in (i%2, 1-i%2):
                with candidate() if path else nullcontext():
                    before = perf_counter_ns()
                    for args in rows:
                        cold_sides.boundary(*args)
                    times[path].append((perf_counter_ns()-before)/len(rows)/1.e6)
    print("boundary ms, original / candidate", *[round(median(t), 4) for t in times])


if __name__ == "__main__":
    try:
        if sys.argv[1:] == ["--timing"]:
            timing()
        else:
            unittest.main()
    finally:
        print(memory_guard.peak())
