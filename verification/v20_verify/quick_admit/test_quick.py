"""In-memory checks of ordered foregrounds and the original Joined routing."""
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
VERIFY = HERE.parent
sys.path[:0] = [str(VERIFY / "real_rim"), str(VERIFY / "roof_edges"),
                str(VERIFY), str(VERIFY.parents[1] / "software/host_pc")]

guard = None
if __name__ == "__main__" and os.name == "nt":
    import memory_guard as guard
    guard.LIMIT = 149*guard.MiB
    guard.restrict()

from copy import copy
from types import SimpleNamespace
from unittest import TestCase, main
from unittest.mock import patch
from weakref import ref
import numpy as np
import cv2

import timed
from quick_admit.adapter import prepare
from geometry_v11.v20 import extent, still_fast, wire
from geometry_v11.v20.perimeter.scene import Scene, mean
from geometry_v11.v20.quick_admit import _FullScene, bind
from geometry_v11.v20.requested.regions import Ordered
from geometry_v11.v20.roof_edges import observe as roof

split = timed.seq.split
CAM = dict(width=1280, height=720, fx=1100., fy=1100., cx=640., cy=360.,
           d_cx=0., baseline_mm=30.)
SHAPE = (64, 80)


def burst():
    shots = []
    for i in range(8):
        f = np.zeros(SHAPE, wire.DTYPE)
        f["raw_left"][0, 0] = 2*i+1
        f["raw_right"][0, 0] = 2*i+2
        f["left"], f["right"] = 20+i, 50+i
        f["conf"] = 2
        f["disp_q"] = 5*64+i
        f["disp_q"][8:56, 12:68] += 5*64
        f.flags.writeable = False
        shots.append(f)
    return tuple(shots)


class Tiny(Scene):
    """Small measured grid with one complete component on a synthetic plane."""
    def __init__(self, frames, cam):
        self.step = 4
        y, x = np.mgrid[:SHAPE[0]:4, :SHAPE[1]:4]
        self.cam, self.shape = cam, y.shape
        self.uv = np.column_stack((x.ravel(), y.ravel()))
        self.rays = np.column_stack(((x.ravel()-40)/cam["fx"],
                                     (y.ravel()-32)/cam["fy"], np.ones(x.size)))
        self.fb = cam["fx"]*cam["baseline_mm"]
        self.eyes = tuple(mean(frames, key) for key in ("left", "right"))
        self.code = np.median([f["disp_q"][y, x] for f in frames], axis=0).ravel()/64.
        self.ground = SimpleNamespace(disparity=np.array([0., 0., 5.]),
                                      n=np.array([0., -1., 0.]), residual=.005)


class Foreground(TestCase):
    def test_order_copy_lifetime(self):
        frames = burst()
        original = Tiny(frames, CAM)
        wrapped = _FullScene(original, lambda: None)
        pts = wrapped.foreground()
        self.assertEqual(pts.tobytes(), original.foreground().tobytes())
        self.assertEqual(pts.shape, (168, 3))
        self.assertFalse(pts.flags.writeable)
        self.assertIs(wrapped.foreground(), pts)
        self.assertIsNot(_FullScene(original, lambda: None).foreground(), pts)
        self.assertIs(type(copy(wrapped)), Tiny)
        for half in (split.half, roof.half):
            a, b = (half(SimpleNamespace(s=wrapped), part).s
                    for part in (frames[:4], frames[4:]))
            self.assertIsNot(a, b)
            self.assertIs(type(a), Tiny)
            self.assertEqual([s.eyes[0][0, 0] for s in (a, b, original)], [21.5, 25.5, 23.5])
            self.assertEqual([s.code[0] for s in (a, b, original)],
                             [5+1.5/64., 5+5.5/64., 5+3.5/64.])
            for left, right in ((a, b), (a, original), (b, original)):
                self.assertFalse(np.shares_memory(left.code, right.code))
                self.assertFalse(np.shares_memory(left.eyes[0], right.eyes[0]))
        weak = ref(pts)
        del pts, wrapped
        self.assertIsNone(weak())

    def test_refusals(self):
        scene = Tiny(burst(), CAM)
        for reason in ("no_standing_object", "no_support"):
            if reason == "no_support":
                scene.ground = None
            else:
                scene.code[:] = 5.
            for item in (scene, _FullScene(scene, lambda: None)):
                with self.assertRaisesRegex(ValueError, reason):
                    item.foreground()


class Routing(TestCase):
    """Use real split checks. Replace the expensive optical response functions."""
    def setUp(self):
        self.frames = burst()
        self.path = "original"
        self.scans = 0
        ordered = Ordered.foreground

        def count(scene):
            self.scans += 1
            return ordered(scene)

        def pose():
            return SimpleNamespace(points=lambda: np.tile([0., 0., 500.], (8, 1)))

        def ends(profile):
            if self.path == "original":
                return np.array([-20., 20.])
            if self.path.startswith("planar"):
                raise ValueError("no_supported_transition")
            raise ValueError("missing_wall")

        def start(profile):
            profile.ends()
            return pose()

        def read(profile, record):
            record.update(q=profile.s.code[0], eye=float(profile.s.eyes[0][0, 0]))

        def recover(profile, sides, *, evidence):
            read(profile, evidence)
            shift = float(evidence["eye"] > 25.) if self.path == "planar_bad" else 0.
            evidence.update(axis=1, sign=1, location=18.+shift)
            return np.array([-18., 18.])

        def observe(profile, record):
            read(profile, record)
            sign = -1 if self.path == "roof_bad" and record["eye"] > 25. else 1
            record["edges"] = [dict(sign=sign) for _ in range(4)]
            return pose()

        def scores(profile):
            return [dict(inward=d, before_support=dict(u=20.*d)) for d in (-1, 1)]

        r = still_fast.r
        for target, name, fn in (
                (still_fast, "HD", SHAPE), (extent, "Scene", Tiny),
                (Ordered, "foreground", count), (extent.Occupancy, "ends", ends),
                (extent.Occupancy, "start", start), (split.probe, "scores", scores),
                (split.observed, "recover", recover), (roof, "observe", observe),
                (r.hd, "geometry", lambda m, c: dict(corners=m["corners"].tolist())),
                (r.lines, "extract", lambda *a, **kw: None), (r, "planes", lambda *a: ())):
            override = patch.object(target, name, fn)
            override.start()
            self.addCleanup(override.stop)

    def test_ordinary_planar_roof_and_refusal(self):
        for mode, chosen in (("original", "original"), ("planar", "planar"),
                             ("roof", "roof"), ("planar_bad", "roof"), ("roof_bad", None)):
            with self.subTest(mode=mode):
                self.path = mode
                self.scans = 0
                old, new = dict(fallback=False), dict(fallback=False)
                ref_shot = still_fast._prepare(
                    self.frames, CAM, lambda s: timed.Joined(s, self.frames, old))
                shot = prepare(self.frames, CAM, new)
                self.assertEqual(self.scans, 1)
                self.assertEqual(new, old)
                self.assertEqual(new.get("method"), chosen)
                self.assertIs(shot.ordinary, chosen is not None)
                self.assertEqual(shot.describe(), ref_shot.describe())
                self.assertEqual(shot.signatures, ref_shot.signatures)
                for name in ("train", "check"):
                    np.testing.assert_array_equal(getattr(shot, name), getattr(ref_shot, name))
                if chosen == "roof":
                    self.assertEqual([row["eye"] for row in new["roof"]["checks"]],
                                     [23.5, 21.5, 25.5])
                if mode == "planar":
                    self.assertEqual(len(new["checks"]), 3)
                if mode == "roof_bad":
                    self.assertIsNone(shot.initial)

    def test_distinct_admissions_and_stop(self):
        with self.assertRaisesRegex(TypeError, "reader_required"):
            bind(None)
        with self.assertRaisesRegex(ValueError, "read_only_hd_burst"):
            prepare(self.frames[:-1], CAM, {})
        with self.assertRaisesRegex(ValueError, "repeated_eye"):
            prepare((self.frames[0],)*8, CAM, {})
        self.assertEqual(self.scans, 0)
        self.path = "roof"
        for _ in range(2):
            self.assertTrue(prepare(self.frames, CAM, {}).ordinary)
        self.assertEqual(self.scans, 2)
        for error in (RuntimeError, ValueError):
            note = {}

            def check():
                if "wall_reject" in note:
                    raise error("cancelled")

            with self.assertRaisesRegex(RuntimeError, "cancelled"):
                prepare(self.frames, CAM, note, checkpoint=check)
            self.assertNotIn("method", note)
            self.assertNotIn("checks", note["roof"])


def measure_foreground():
    """Paired timings of the synthetic sparse grid only, without optical fitting."""
    from statistics import median
    from time import perf_counter

    y, x = np.indices((180, 320))
    scene = Scene.__new__(Scene)
    scene.cam, scene.shape, scene.step = CAM, x.shape, 4
    scene.fb = CAM["fx"]*CAM["baseline_mm"]
    scene.ground = SimpleNamespace(disparity=np.array([0., 0., 5.]), residual=.005)
    scene.uv = np.column_stack((x.ravel(), y.ravel()))*4
    scene.rays = np.column_stack(((x.ravel()-160)/275., (y.ravel()-90)/275., np.ones(x.size)))
    for w, h in ((48, 30), (112, 72), (200, 130)):
        scene.code = np.full(x.shape, 5.)
        scene.code[90-h//2:90+h//2, 160-w//2:160+w//2] = 10.
        scene.code = scene.code.ravel()
        expected = scene.foreground().tobytes()
        durations = [[], []]
        for trial in range(6):
            for path in (trial % 2, 1-trial % 2):
                start = perf_counter()
                s = _FullScene(scene, lambda: None) if path else scene
                first = s.foreground()
                middle = perf_counter()
                second = s.foreground()
                stop = perf_counter()
                if first.tobytes() != expected or second.tobytes() != expected:
                    raise AssertionError("foreground_changed")
                durations[path].append(((middle-start)*1000., (stop-start)*1000.))
                del first, second
        print(f"{w}x{h} grid cells, median ms [one call, two calls]",
              *[[round(median(col), 3) for col in zip(*group)] for group in durations])


if __name__ == "__main__":
    cv2.setNumThreads(1)
    benchmark = "--timing" in sys.argv
    if benchmark:
        sys.argv.remove("--timing")
    result = main(exit=False).result
    if result.wasSuccessful() and benchmark:
        measure_foreground()
    if guard is not None:
        print("peak MiB", guard.peak())
    raise SystemExit(0 if result.wasSuccessful() else 1)
