"""Single-threaded, synthetic checks. No recording, profile or device."""
import ctypes as ct
import inspect
import os
from pathlib import Path
import site
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE.parents[2]/"software/host_pc"),
                str(HERE.parent/"real_rim")]
for name in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS",
             "OMP_NUM_THREADS", "NUMBA_NUM_THREADS"):
    os.environ[name] = "1"


def _restrict():
    import memory_guard as guard
    guard.LIMIT = 164*guard.MiB
    kernel = guard.kernel = ct.WinDLL("kernel32", use_last_error=True)
    kernel.GetCurrentProcess.restype = kernel.CreateJobObjectW.restype = ct.c_void_p
    proc = guard.this = ct.c_void_p(kernel.GetCurrentProcess())
    job = guard.job = ct.c_void_p(kernel.CreateJobObjectW(None, None))
    info = guard._Job(flags=0x200, job_limit=guard.LIMIT)
    mask, system = ct.c_size_t(), ct.c_size_t()
    if (not job or not kernel.SetInformationJobObject(job, 9, ct.byref(info), ct.sizeof(info))
            or not kernel.AssignProcessToJobObject(job, proc)
            or not kernel.GetProcessAffinityMask(proc, ct.byref(mask), ct.byref(system))
            or not kernel.SetProcessAffinityMask(proc, ct.c_size_t(mask.value & -mask.value))
            or not kernel.SetPriorityClass(proc, 0x40)):
        raise ct.WinError(ct.get_last_error())
    return guard


if __name__ == "__main__" and os.name == "nt":
    memory = _restrict()
if sys.flags.no_user_site:
    sys.path.append(site.getusersitepackages())
import numpy as np
import cv2
cv2.setNumThreads(1)
from geometry_v11.optics import native
from geometry_v11.v20.reentry import ground
import floor_consensus as candidate


CAM = dict(width=240, height=180, fx=215., fy=216., cx=119., cy=89.,
           baseline_mm=30., d_cx=.375)
TRUTH = np.array([.5, 15., 22.])
REPORT = __name__ == "__main__" and "--report" in sys.argv
if REPORT:
    sys.argv.remove("--report")


def scene(split=0., obstruction=False):
    y, x = np.indices((CAM["height"], CAM["width"]))
    d = TRUTH[2]+TRUTH[0]*(x-CAM["cx"])/CAM["fx"]+TRUTH[1]*(y-CAM["cy"])/CAM["fy"]
    code = np.rint(64.*(d+CAM["d_cx"])).astype("u2")
    med = np.stack([code]*3)
    med[[0, 2]] += round(split*64)
    pairs = np.ones_like(med, bool)
    if obstruction:
        # A separated foreground layer is visible in the upper left for
        # four frames only. The lower-right floor is stationary throughout.
        front = (y < 87) & (x < 95)
        med[:2, front] += 42
        pairs[:] = (y >= 90) & (x >= 100)
        pairs[:2, front] = True
        med[~pairs] = 65535
    med.flags.writeable = pairs.flags.writeable = False
    return SimpleNamespace(med=med, pairs=pairs)


def corner_error(chart):
    plane = -chart.n*(CAM["fx"]*CAM["baseline_mm"]/chart.h)
    rays = candidate.panels.rays(np.array([[x, y] for x in (0., CAM["width"]-1.)
                                           for y in (CAM["height"]*.5, CAM["height"]-1.)]), CAM)
    return float(np.max(abs(rays@(plane-TRUTH))))


def two_layers(kind, mirror):
    """Two separated, parallel synthetic surfaces, eight distinct Q6 fields."""
    cam = dict(width=640, height=480, fx=573., fy=576., cx=318., cy=238.,
               baseline_mm=30., d_cx=.375)
    y, x = np.ogrid[:480, :640]
    d = TRUTH[2]+TRUTH[0]*(x-cam["cx"])/cam["fx"]+TRUTH[1]*(y-cam["cy"])/cam["fy"]
    codes = np.rint(64.*(d+cam["d_cx"])).astype("u2")
    rng = np.random.default_rng(311)
    u = 639-x if mirror else x
    floor = (y >= 240) & (u >= 267)
    patch = (y < 232) & (u < 253)
    seen = rng.random(codes.shape, dtype="f") < .48
    frames = np.zeros((8, 480, 640), dtype=native.DTYPE)
    for i, frame in enumerate(frames):
        q = rng.integers(-2, 3, size=codes.shape, dtype="i2")
        frame["disp_q"] = codes+q
        active = seen | (rng.random(codes.shape, dtype="f") < .1)
        frame["conf"][active & floor] = 0xc2
        if i < 4 or kind != "missing":
            frame["conf"][active & patch] = 0xc2
        if i < 4 or kind != "changed":
            frame["disp_q"][patch] = codes[patch]+q[patch]+(-42 if mirror else 42)
    frames.flags.writeable = False
    return native.Evidence(frames), cam


class Consensus(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not native.connect():
            # Same formula and float precision as the existing synthetic
            # compatibility tests. No compiler or generated binaries.
            sys.path.insert(0, str(HERE.parent/"floor_balance"))
            from test_balanced import equations
            backend = patch.object(native, "equations", equations)
            backend.start()
            cls.addClassCleanup(backend.stop)
        if __name__ == "__main__":
            print("backend", "native" if native.LIB else "numpy", flush=True)

    def test_clean_exact_and_provider(self):
        self.assertEqual(inspect.signature(ground.fit), inspect.signature(candidate.fit))
        ev, log = scene(), {}
        ref, previous = ground.fit(ev, CAM, .2)
        calls = []

        def sample(data, slot, camera):
            calls.append(slot)
            return ground.sample(data, slot, camera)

        provider = SimpleNamespace(sample=sample, score=ground.score)
        chart, current = candidate.fit_with_log(ev, CAM, .2, log, numeric=provider)
        self.assertEqual(calls, [1, 2, 0])
        self.assertEqual(previous, current)
        self.assertEqual(tuple(x.tobytes() for x in ref.scan), tuple(x.tobytes() for x in chart.scan))
        self.assertLess(corner_error(chart), .001)
        self.assertEqual(sum(log[f"slot{i}_excluded_tiles"] for i in range(3)), 0)
        self.assertTrue(all(type(v) in (str, float, int) for v in log.values()))

    def test_separated_layer(self):
        ev, log = scene(obstruction=True), {}
        with self.assertRaisesRegex(ValueError, "^inconsistent_floor$"):
            ground.fit(ev, CAM, 0.)
        chart, meta = candidate.fit_with_log(ev, CAM, 0., log)
        self.assertGreater(log["slot1_excluded_tiles"], 0)
        self.assertEqual(log["slot2_excluded_tiles"], 0)
        self.assertLess(corner_error(chart), .001)
        self.assertLess(max(meta["split_error_px"]), .001)

    def test_temporal_disagreement(self):
        for diff in (.625, 1.125):
            with self.subTest(diff=diff):
                log = {}
                with self.assertRaisesRegex(ValueError, "^inconsistent_floor$"):
                    candidate.fit_with_log(scene(diff), CAM, 0., log)
                self.assertGreater(log["max_error_px"], log["limit_px"])

    def test_changed_layer_cannot_be_trimmed_away(self):
        # Both time halves *measured* the same upper-left rays. Treating
        # the first as a static outlier would hide an actual layer change.
        ev, clean, log = scene(obstruction=True), scene(), {}
        med, pairs = ev.med.copy(), ev.pairs.copy()
        changed = pairs[1] & ~pairs[2]
        med[2, changed] = clean.med[2, changed]
        pairs[2, changed] = True
        data = SimpleNamespace(med=med, pairs=pairs)
        with self.assertRaisesRegex(ValueError, "^inconsistent_floor$"):
            ground.fit(data, CAM, 0.)
        with self.assertRaisesRegex(ValueError, "^inconsistent_floor$"):
            candidate.fit_with_log(data, CAM, 0., log)
        self.assertGreater(log["disputed_tiles"], 0)
        self.assertLess(log["max_error_px"], log["limit_px"])

    def test_rotated_planes_with_opposite_signed_edges(self):
        # The upper median of equal halves is a V. The pooled estimate can
        # be within the limit of each plane despite a larger measured jump.
        ev, log = scene(), {}
        med = ev.med.copy()
        x = np.arange(CAM["width"])-CAM["cx"]
        med[2] = med[1]+np.rint(41*x/(CAM["width"]*.5)).astype("i2")
        med[0] = np.maximum(med[1], med[2])
        data = SimpleNamespace(med=med, pairs=ev.pairs)
        ground.fit(data, CAM, 0.)
        with self.assertRaisesRegex(ValueError, "^inconsistent_floor$"):
            candidate.fit_with_log(data, CAM, 0., log)
        self.assertEqual(sum(log[f"slot{i}_excluded_tiles"] for i in range(3)), 0)
        self.assertGreater(log["disputed_tiles"], 0)
        self.assertLess(log["max_error_px"], log["limit_px"])
        # The same corner gap with no observations at the two edges does
        # not establish a measured conflict. Do not extrapolate a veto.
        pairs = ev.pairs.copy()
        pairs[:, :, :60] = False
        pairs[:, :, -60:] = False
        data = SimpleNamespace(med=med, pairs=pairs)
        actual = candidate.fit_with_log(data, CAM, 0., log)[1]
        self.assertEqual(ground.fit(data, CAM, 0.)[1], actual)
        self.assertGreater(2*log["half_gap_px"], log["limit_px"])
        self.assertEqual(log["disputed_tiles"], 0)

    def test_vga_separated_layers_both_sides(self):
        if not native.LIB:
            self.skipTest("requires installed native burst reduction")
        for kind in ("missing", "static", "changed"):
            for mirror in (False, True):
                with self.subTest(kind=kind, mirror=mirror):
                    ev, cam = two_layers(kind, mirror)
                    rays = candidate.panels.rays(np.array([[u, v] for u in (0., 639.)
                                                           for v in (240., 479.)]), cam)

                    def error(chart):
                        plane = -chart.n*(cam["fx"]*cam["baseline_mm"]/chart.h)
                        return float(np.max(abs(rays@(plane-TRUTH))))

                    log = {}
                    if kind == "changed":
                        baseline = error(ground.fit(ev, cam, 0.)[0])
                        with self.assertRaisesRegex(ValueError, "^inconsistent_floor$"):
                            candidate.fit_with_log(ev, cam, 0., log)
                        self.assertGreater(log["disputed_tiles"], 0)
                        result = "inconsistent_floor"
                    else:
                        if kind == "missing":
                            with self.assertRaisesRegex(ValueError, "^inconsistent_floor$"):
                                ground.fit(ev, cam, 0.)
                            baseline = "inconsistent_floor"
                        else:
                            baseline = error(ground.fit(ev, cam, 0.)[0])
                            self.assertGreater(baseline, .4)
                        current = candidate.fit_with_log(ev, cam, 0., log)[0]
                        result = error(current)
                        self.assertLess(result, .02)
                        self.assertEqual(log["disputed_tiles"], 0)
                    if REPORT:
                        print(dict(kind=kind, mirror=mirror, before=baseline, after=result,
                                   disputed_tiles=log["disputed_tiles"]))
                    del ev

    def test_vga_eight_distinct_q6_frames(self):
        if not native.LIB:
            self.skipTest("requires installed native burst reduction")
        cam = dict(width=640, height=480, fx=510., fy=514., cx=318., cy=242.,
                   baseline_mm=40., d_cx=.375)
        y, x = np.ogrid[:480, :640]
        d = 20.+.3*(x-cam["cx"])/cam["fx"]+18.*(y-cam["cy"])/cam["fy"]
        codes = np.rint(64.*(d+cam["d_cx"])).astype("u2")
        rng = np.random.default_rng(317)
        stable = rng.random(codes.shape, dtype="f") < .085
        frames = np.zeros((8, 480, 640), dtype=native.DTYPE)
        for frame in frames:
            q = rng.integers(-3, 4, size=codes.shape, dtype="i2")
            frame["disp_q"] = codes+q
            frame["conf"][stable | (rng.random(codes.shape, dtype="f") < .13)] = 0xc2
        frames.flags.writeable = False
        ev, log = native.Evidence(frames), {}
        before = ground.fit(ev, cam, .2)
        after = candidate.fit_with_log(ev, cam, .2, log)
        self.assertEqual(before[1], after[1])
        self.assertEqual(tuple(x.tobytes() for x in before[0].scan),
                         tuple(x.tobytes() for x in after[0].scan))
        self.assertEqual(log["disputed_tiles"], 0)

    def test_motion_and_missing_floor(self):
        ev = scene()
        for motion in (-.1, 1.001, np.nan):
            with self.assertRaisesRegex(ValueError, "^moved_surface$"):
                candidate.fit(ev, CAM, motion)
        for slot in (1, 2, 0):
            mask = ev.pairs.copy()
            mask[slot] = False
            with self.assertRaisesRegex(ValueError, "sparse_confirmed_floor|too_few_floor_returns"):
                candidate.fit(SimpleNamespace(med=ev.med, pairs=mask), CAM, 0.)
        mask = ev.pairs.copy()
        mask[:, :, 72:] = False
        with self.assertRaisesRegex(ValueError, "sparse_confirmed_floor|no_lower_span"):
            candidate.fit(SimpleNamespace(med=ev.med, pairs=mask), CAM, 0.)


if __name__ == "__main__":
    try:
        unittest.main()
    finally:
        if os.name == "nt":
            print(memory.peak())
