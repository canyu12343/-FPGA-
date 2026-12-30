"""Analytic solids only. No sealed input or station required."""
from dataclasses import replace
from unittest.mock import patch
import unittest

if __package__:
    from . import _guard
else:
    import _guard
if __name__ == "__main__":
    _guard.restrict()

import numpy as np
if __package__:
    from .forecast import translated, oracle
else:
    from forecast import translated, oracle
from vantage.test_vantage import fixture, VGA, HD
from geometry_v11.optics.projective import Pose
from geometry_v11.v20.first_view import approach, printed


def points(cam, angle, **kw):
    p = np.asarray(fixture(cam, angle, **kw)["corners"])
    p.flags.writeable = False
    return p


class DistanceOnly(unittest.TestCase):
    def setUp(self):
        _guard.room()

    def check_move(self, p, cam, expected):
        shape = oracle.shape(p, cam)
        self.assertEqual(printed.start(p, cam, shape)[0], "absent")
        cue = approach.suggest(p, cam, shape)
        self.assertIsNotNone(cue)
        self.assertEqual(cue["direction"], expected)
        self.assertIs(type(cue["move_mm"]), int)
        self.assertGreater(cue["move_mm"], 0)
        self.assertLessEqual(cue["move_mm"], 1000)
        self.assertEqual(cue, dict(direction=expected, move_mm=cue["move_mm"],
                                   check_clear_path=True, recheck_required=True,
                                   diagnostic_only=True, simulated=True, first_unrecorded=True,
                                   accuracy_verified=False, metric_authorized=False))
        sign = -1 if expected == "nearer" else 1
        for error in (0, -25, 25):
            _guard.room()
            target = translated(p, cam, sign*cue["move_mm"]+error)
            state = printed.start(target, cam, oracle.shape(target, cam))[0]
            self.assertIn(state, ("direct", "setup"))
        return cue

    def test_nearer_for_aperture_and_corner_renaming(self):
        target = points(VGA, 13., depth=1350., x=40., roll=-4.)
        p = translated(target, VGA, 1000.)
        cue = self.check_move(p, VGA, "nearer")
        for ids in (np.arange(8)^2, np.arange(8)^6, [0, 1, 4, 5, 2, 3, 6, 7]):
            _guard.room()
            moved = p[ids]
            self.assertEqual(cue, approach.suggest(moved, VGA, oracle.shape(moved, VGA)))

    def test_farther_for_disparity_during_turn(self):
        cam = dict(VGA, d_cx=78.)
        p = points(cam, 0., depth=1300.)
        self.assertTrue(approach._framed(p, cam))
        self.assertFalse(approach._framed(points(cam, 50., depth=1300.), cam))
        self.check_move(p, cam, "farther")

    def test_no_movement_for_existing_route(self):
        p = points(VGA, 13., depth=1350., x=40., roll=-4.)
        s = oracle.shape(p, VGA)
        self.assertNotEqual(printed.start(p, VGA, s)[0], "absent")
        with patch.object(approach, "_candidates", side_effect=AssertionError("unneeded search")):
            self.assertIsNone(approach.suggest(p, VGA, s))

    def test_ground_axis_roll_and_translation_envelope(self):
        for cam in (VGA, HD):
            p = points(cam, -26., depth=1900., x=120., tilt=16., roll=13.)
            pose = Pose.read(p, cam)
            _, axis = approach._axis(pose, cam, oracle.shape(p, cam))
            self.assertAlmostEqual(axis@pose.axes[0], 0.)
            self.assertGreater(axis[2], 0.)
            self.assertGreater(abs(axis[1]), .1)
            for d in (-300., 300.):
                moved = translated(p, cam, d)
                np.testing.assert_allclose(moved, p+d*axis, atol=1.e-8)
                self.assertTrue(approach._framed(moved, cam))
                np.testing.assert_allclose(moved@pose.axes[0], p@pose.axes[0], atol=1.e-8)

    def test_invalid_or_unreachable(self):
        p = points(VGA, 31., depth=3500., width=40.)
        shape = oracle.shape(p, VGA)
        self.assertIsNone(approach.suggest(p, VGA, shape))
        with self.assertRaisesRegex(ValueError, "pose_mismatch"):
            approach.suggest(p, VGA, replace(shape, distance=shape.distance+10))
        with self.assertRaises(ValueError):
            approach.suggest(p+np.array([0., 0., -4000.]), VGA, shape)
        with self.assertRaisesRegex(ValueError, "ambiguous_floor_axis"):
            upturned = p[np.arange(8)^1]
            approach.suggest(upturned, VGA, oracle.shape(upturned, VGA))
        cam = dict(VGA, d_cx=90.)
        p = points(cam, 37., depth=1300.)
        self.assertFalse(approach._framed(p, cam))
        self.assertIsNone(approach.suggest(p, cam, oracle.shape(p, cam)))

    def test_limit_and_deadline_never_yield_partial_advice(self):
        p = points(VGA, 15., depth=1800.)
        shape = oracle.shape(p, VGA)
        with patch.object(approach, "_candidates", return_value=approach.STEPS):
            with patch.object(printed, "start", return_value=("absent", None)) as start, \
                    patch.object(printed, "possible", return_value=False) as possible:
                self.assertIsNone(approach.suggest(p, VGA, shape))
                self.assertEqual(start.call_count, 1)
                self.assertGreater(possible.call_count, 0)
                self.assertLessEqual(possible.call_count, approach.MAX_CHECKS)
            first = ("absent", None)
            with patch.object(printed, "start", return_value=first), \
                    patch.object(printed, "possible", side_effect=[True, True, False]):
                self.assertIsNone(approach.suggest(p, VGA, shape))
            with patch.object(printed, "start", return_value=first), \
                 patch.object(printed, "possible", side_effect=[True, True, True]), \
                 patch.object(approach, "perf_counter", side_effect=[0.]*6+[2.]):
                self.assertIsNone(approach.suggest(p, VGA, shape, deadline=1.))
        for limit in (0., float("nan"), float("inf")):
            self.assertIsNone(approach.suggest(p, VGA, shape, deadline=limit))


if __name__ == "__main__":
    try:
        unittest.main()
    finally:
        print(_guard.peak())
