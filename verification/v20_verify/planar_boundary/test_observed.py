"""Analytic carton edges. No movie, archive, or hardware required."""
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import TestCase, main
from unittest.mock import patch
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from planar_boundary import split, observed as o
from geometry_v11.v20 import extent
import numpy as np


def carton(direction=1, slope=0., far=True, crop=False, extra=False):
    x0 = -64.*direction
    f = 420.
    y, x = np.mgrid[0:120:4, -96:96:4]
    x, y = x.ravel(), y.ravel()
    theta = np.pi/4
    d = 24.
    hinge = 0.
    q = o.plane(x, theta, hinge, d, f)
    if far:
        q[(x-x0)*direction < 0] -= 5.
    p = Obj(l=-60., h=60., t=0., height=120., f=f, margin=15., radius=5.,
            basis=np.eye(3), s=Obj(step=4, code=q))
    p.limits = lambda: [-55., 55.]
    p.rib = lambda ends: (theta, hinge, d, .01, None)
    p.rays = lambda u, v: np.stack(np.broadcast_arrays(u/f, v/f, np.ones_like(u)), -1)
    p.s.rays = p.rays(x, y)
    p.s.cam = dict(width=360, height=240, cx=70. if crop else 180., cy=30., fy=f, d_cx=0.)

    def image(i, u, v, shift):
        t = (u-x0)*direction + slope*i
        base = 52.*np.tanh(t)
        if extra:
            base += 48.*np.tanh(t-3.5)
        return 127.+base+np.zeros_like(v)
    p.image = image
    sides = [dict(passes=(a != direction), diagnosis="best_removed_by_support",
                  limit=-55.*a, start=-60.*a, inward=a, best=dict(u=-58.*a)) for a in (1, -1)]
    return p, sides


class Rim(TestCase):
    def test_both_handings_edge_and_no_change_to_other_end(self):
        for d in (-1, 1):
            profile, sides = carton(d)
            row = {}
            ends = o.recover(profile, sides, evidence=row)
            k = int(d < 0)
            self.assertEqual(row["axis"], k)
            self.assertAlmostEqual(ends[k], -64*d, places=3)
            self.assertEqual(ends[1-k], sides[1-k]["best"]["u"])

    def test_suppress_one_eye_or_a_reversed_polarity(self):
        x = np.arange(-12, 12)
        a = np.repeat((75.*np.tanh(x))[None, :], 24, axis=0)
        self.assertTrue(np.max(o.responses(np.stack([a, a]))) > .18)
        for b in (-a, np.zeros_like(a)):
            self.assertTrue(np.all(o.responses(np.stack([a, b])) <= .18))
        x = np.arange(-32, 32)
        a = np.repeat((75.*np.tanh(x))[None, :], 24, axis=0)
        self.assertTrue(o.coincident(np.stack([a, a]), x*.25, 0.))
        b = np.roll(a, 10, axis=1)
        self.assertFalse(o.coincident(np.stack([a, b]), x*.25, 1.25))

    def test_partial_foreground_does_not_certify(self):
        image = np.zeros((2, 40, 72))
        image[:, :20, 40:] = 170.
        self.assertFalse(o.responses(image).any())
        image[1, 22, 2] = np.nan
        with self.assertRaisesRegex(ValueError, "nonfinite_edge"):
            o.responses(image)

    def test_no_forced_outside_or_clipping(self):
        for kwargs in (dict(far=False), dict(crop=True), dict(extra=True), dict(slope=8.)):
            with self.subTest(kwargs=kwargs), self.assertRaisesRegex(
                    ValueError, "no_unique_depth_step|no_bilateral_rim"):
                o.recover(*carton(**kwargs))
        for mode in ("none", "both"):
            p, sides = carton()
            for s in sides:
                s["passes"] = mode == "none"
            with self.assertRaisesRegex(ValueError, "no_single_missing_side"):
                o.recover(p, sides)

    def test_native_mask_support_is_not_a_correction_target(self):
        p, sides = carton()
        sides[0]["limit"] -= .1
        with self.assertRaisesRegex(ValueError, "changed_limits"):
            o.recover(p, sides)
        p.limits = lambda: [-45., 55.]
        sides[0]["limit"] = -45.
        with self.assertRaisesRegex(ValueError, "missing_native_bound"):
            o.recover(p, sides)
        p.limits = lambda: [-67., 55.]
        sides[0]["limit"] = -67.
        with self.assertRaisesRegex(ValueError, "no_bilateral_rim"):
            o.recover(p, sides)

    def test_history_location_and_sign_agree(self):
        a = dict(axis=1, sign=1, location=41.25)
        self.assertEqual(split.consensus([a, a, dict(a, location=41.75)]), .5)
        for mismatch in (dict(a, location=41.751), dict(a, sign=-1),
                         dict(a, axis=0), dict(a, location=float("nan"))):
            with self.assertRaises(ValueError):
                split.consensus([a, mismatch, a])

    def test_reader_does_not_retain_bursts_with_gc_disabled(self):
        import weakref
        import gc
        enabled = gc.isenabled()
        gc.disable()
        try:
            frames = np.empty(8, "u1")
            watcher = weakref.ref(frames)
            read = split.reader(frames, {})
            del frames, read
            self.assertIsNone(watcher())
        finally:
            if enabled:
                gc.enable()

    def test_keep_original_acceptance_and_veto(self):
        p = object.__new__(split.Binocular)
        with patch.object(extent.Occupancy, "ends", return_value=[1, 2]):
            self.assertEqual(p.ends(), [1, 2])
        with patch.object(extent.Occupancy, "ends", side_effect=ValueError("missing_roof")):
            with self.assertRaisesRegex(ValueError, "missing_roof"):
                p.ends()

    def test_equal_foreground_code_but_bad_half_is_not_a_vote(self):
        p = Obj(s=Obj(uv=np.array([[0, 0], [1, 0]]), cam=dict(d_cx=1.)))
        first = np.zeros((4, 1, 2), dtype=split.wire.DTYPE)
        for j, frame in enumerate(first):
            frame["disp_q"][0] = (640+j*16, 1920-j*16)
        ok = np.array([[1,1], [1,0], [0,1], [0,1]], bool)
        with patch.object(split.wire, "reliable", return_value=ok):
            s = split.half(p, first)
            np.testing.assert_array_equal(s.s.code, [9.125, 28.5])
            self.assertFalse(hasattr(p.s, "code"))
            ok[1,0] = False
            with self.assertRaisesRegex(ValueError, "missing_split_support"):
                split.half(p, first)


if __name__ == "__main__":
    main()
