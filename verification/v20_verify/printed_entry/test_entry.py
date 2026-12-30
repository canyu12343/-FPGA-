"""Analytic stereo tests. Do not read any capture, prediction or label."""
from inspect import signature
from types import SimpleNamespace
import sys
import unittest

if __package__:
    from . import _runtime as runtime
else:
    import _runtime as runtime
if __name__ == "__main__":
    runtime.restrict()
import numpy as np
sys.path.insert(0, str(runtime.HERE.parent/"tour"))
from test_arc import fixture, sample, rotate, VGA, HD

from geometry_v11.joint import lines
from geometry_v11.quality import pose_advice as q
from geometry_v11.v20 import aimed, first_view, multiview as mv, tour, turn_compare
from geometry_v11.v20.first_view import printed as trial


def landings(cue):
    if isinstance(cue, aimed.Target):
        turn, tol = cue.turn, cue.tolerance
    else:
        turn = cue["angle_deg"]*(1 if cue["away"] == "right" else -1)
        tol = cue["tolerance_deg"]
    r = int(tol/q.STEP)
    return int(turn/q.STEP)+np.arange(-r, r+1)


def visible(points, cam):
    side = lines.facing(np.asarray(points), cam)[:, 1:]
    if not (side.sum(0) == 1).all():
        raise AssertionError("missing physical wall")
    return tuple(side.argmax(0))


def actual(points, cam):
    return SimpleNamespace(visit=SimpleNamespace(corners=points, shape=sample(points, cam)))


class PrintedEntry(unittest.TestCase):
    def test_block_minimum_includes_both_ends(self):
        rng = np.random.default_rng(62)
        for size in ((2*trial.L+1,), (0, 2*trial.L+1), (130, 2*trial.L+1)):
            x = rng.integers(0, 100, size=size).astype(float)
            for r in (1, 4, 10):
                j = np.arange(-trial.L+r, trial.L-r+1)
                ref = np.lib.stride_tricks.sliding_window_view(x, 2*r+1, axis=-1).min(-1)
                np.testing.assert_array_equal(trial._worst(x, r, j), ref)

    def test_shared_projection_matches_two_separate_plans(self):
        from geometry_v11.panels import Rejected
        for cam in (VGA, HD):
            for degrees in (0., 12., 27., 40., 68., 84.):
                p = np.asarray(fixture(cam, degrees)["corners"])
                m = sample(p, cam)
                try:
                    route = trial.plan(p, cam, [m])
                except Rejected as e:
                    self.assertIn(str(e), ("aim_outside", "aim_two_walls", "aim_support"))
                    route = None
                old = None if route else trial.suggest(p, cam, m)
                kind = "direct" if route else "setup" if old else "absent"
                self.assertEqual(trial.start(p, cam, m), (kind, old))
                self.assertEqual(trial.possible(p, cam, m), kind != "absent")
                arc = tour.Arc(p, cam, [m])
                side = trial._panels(p, cam)
                self.assertEqual(trial._possible_setup(arc, side), trial._setup(arc, side) is not None)

    def setUp(self):
        runtime.room()

    def test_same_advisory_api_and_invariant_corner_names(self):
        self.assertEqual(signature(trial.suggest), signature(first_view.suggest))
        self.assertEqual(signature(trial.plan), signature(aimed.plan))
        p = np.asarray(fixture(VGA, 13., depth=1350., x=40., roll=-4.)["corners"])
        p.flags.writeable = False
        cue = trial.suggest(p, VGA, sample(p, VGA))
        self.assertIsNotNone(cue)
        self.assertEqual(set(cue), set(first_view.suggest(p, VGA, sample(p, VGA))))
        self.assertTrue(cue["first_unrecorded"] and cue["support_checked"])
        self.assertFalse(cue["accuracy_verified"])
        self.assertFalse(set(cue) & {"model", "dims", "corners", "token", "next"})
        for ids in (np.arange(8)^2, np.arange(8)^6, [0, 1, 4, 5, 2, 3, 6, 7]):
            after = trial.suggest(p[ids], VGA, sample(p[ids], VGA))
            self.assertEqual((cue["angle_deg"], cue["away"], cue["tolerance_deg"]),
                             (after["angle_deg"], after["away"], after["tolerance_deg"]))
            np.testing.assert_allclose(cue["stop_deg"], after["stop_deg"], atol=1.e-8)

    def test_two_wall_swaps_do_not_cancel(self):
        # All three have distinct folded bearings (60, 76 and 44 deg).
        # The middle view shows the other end of the box.
        a, b, c = (np.asarray(fixture(VGA, t, depth=1100.)["corners"])
                   for t in (60., 104., 44.))
        self.assertEqual(visible(a, VGA), visible(c, VGA))
        self.assertNotEqual(visible(a, VGA), visible(b, VGA))
        arc = tour.Arc(a, VGA, [sample(a, VGA)])
        src, _, _, ordinary = first_view._sweep(arc)
        _, _, _, printed, _ = trial._sweep(arc, trial._panels(a, VGA))
        for start, delta in ((0, 44), (44, -60)):
            i = src.tolist().index(tour.ZERO+int(start/q.STEP))
            j = q.LIMIT+int(delta/q.STEP)
            self.assertTrue(ordinary[i, j])
            self.assertFalse(printed[i, j])
        # Verify that the additional measured-leg check catches a wall
        # exchange despite an otherwise legal turn and bearing.
        target = aimed.Target(44, 2, 74., 78., 22, 15, 22)
        old, new = sample(a, VGA), sample(b, VGA)
        mv.novelty([old], new)
        target.check(a, b, new, VGA)
        with self.assertRaisesRegex(ValueError, "changed_panels"):
            trial.check_arrival(a, b, VGA, [old], new, target)

    def test_physical_labels_beyond_the_wrapped_table(self):
        p = fixture(VGA, 60., depth=1100.)["corners"]
        arc = tour.Arc(p, VGA, [sample(p, VGA)])
        src, _, end, ordinary = first_view._sweep(arc)
        _, _, _, printed, _ = trial._sweep(arc, trial._panels(p, VGA))
        wrapped = abs(end-q.LIMIT-tour.ZERO) > tour.ZERO
        checked = {}
        for desired in (True, False):
            rows, cols = np.nonzero(wrapped & ordinary & (printed == desired))
            self.assertTrue(len(rows))
            checked[desired] = 0
            for k in np.unique(np.linspace(0, len(rows)-1, 9).astype(int)):
                i, j = rows[k], cols[k]
                angle_b = 60.+(src[i]-tour.ZERO)*q.STEP
                angle_c = angle_b+(j-q.LIMIT)*q.STEP
                # Actual angles, without any half-turn folding.
                b = fixture(VGA, angle_b, depth=1100.)["corners"]
                c = fixture(VGA, angle_c, depth=1100.)["corners"]
                self.assertEqual(visible(b, VGA) == visible(c, VGA), desired)
                checked[desired] += 1
        self.assertTrue(all(checked.values()))

    def test_every_setup_landing_and_all_second_errors(self):
        cam = VGA
        p = fixture(cam, 15., depth=1400.)["corners"]
        cue = trial.suggest(p, cam, sample(p, cam))
        self.assertIsNotNone(cue)
        arc = tour.Arc(p, cam, [sample(p, cam)])
        lower = trial._openings(arc, trial._panels(p, cam))
        for k in landings(cue):
            runtime.room()
            a = rotate(p, cam, k)
            first = actual(a, cam)
            target = trial.plan(a, cam, [first.visit.shape])
            self.assertIsNotNone(target)
            self.assertEqual(target, turn_compare.same_panels([first], cam))
            self.assertGreaterEqual(lower[q.LIMIT+k], q.MIN_SPAN)
            for step in landings(target):
                self.assertEqual(visible(a, cam), visible(rotate(a, cam, step), cam))
        # Independently replan from each actual B, including both endpoints.
        # The final command can depend on where B landed.
        a = rotate(p, cam, landings(cue)[0])
        first = actual(a, cam)
        previous = [first.visit.shape]
        target = trial.plan(a, cam, previous)
        for k in landings(target):
            runtime.room()
            b = rotate(a, cam, k)
            observed = sample(b, cam)
            trial.check_arrival(a, b, cam, previous, observed, target)
            names = [0, 1, 4, 5, 2, 3, 6, 7]
            renamed = b[names]
            trial.check_arrival(a, renamed, cam, previous, sample(renamed, cam), target)
            second = previous+[observed]
            last = trial.plan(b, cam, second)
            self.assertIsNotNone(last)
            self.assertEqual(last, turn_compare.same_panels([first, actual(b, cam)], cam))
            self.assertGreaterEqual(last.face_px, int(lower[q.LIMIT+landings(cue)[0]]))
            for step in landings(last):
                c = rotate(b, cam, step)
                mv.novelty(second, sample(c, cam))
                last.check(b, c, sample(c, cam), cam)
                self.assertEqual(visible(a, cam), visible(c, cam))
            c = rotate(b, cam, landings(last)[-1])
            trial.check_arrival(b, c, cam, second, sample(c, cam), last)

    def test_measured_angle_is_not_replaced_by_nominal(self):
        cam = HD
        points = fixture(cam, -13., depth=1910., roll=5.)["corners"]
        cue = trial.suggest(points, cam, sample(points, cam))
        self.assertIsNotNone(cue)
        a = rotate(points, cam, landings(cue)[-1])
        history = [sample(a, cam)]
        t = trial.plan(a, cam, history)
        self.assertIsNotNone(t)
        # A physically measured, off-grid arrival; generate directly
        # instead of indexing the table of 0.5-degree poses.
        angle = -13.+landings(cue)[-1]*q.STEP+t.turn+.13
        b = np.asarray(fixture(cam, angle, depth=1910., roll=5.)["corners"])
        trial.check_arrival(a, b, cam, history, sample(b, cam), t)
        self.assertEqual(trial.plan(b, cam, history+[sample(b, cam)]),
                         turn_compare.same_panels([actual(a, cam), actual(b, cam)], cam))
        wrong = np.asarray(fixture(cam, angle+t.tolerance+1., depth=1910., roll=5.)["corners"])
        with self.assertRaises(ValueError):
            trial.check_arrival(a, wrong, cam, history, sample(wrong, cam), t)

    def test_disparity_clipping_thin_and_near_square(self):
        p = np.asarray(fixture(VGA, 31., width=48., depth=1600.)["corners"])
        self.assertIsNone(trial.suggest(p, VGA, sample(p, VGA)))
        cam = dict(VGA, d_cx=90.)
        p = np.asarray(fixture(cam, 40., depth=1150.)["corners"])
        self.assertIsNone(trial.suggest(p, cam, sample(p, cam)))
        p = np.asarray(fixture(VGA, 20., width=416., depth=1280.)["corners"])
        cue = trial.suggest(p, VGA, sample(p, VGA))
        if cue:
            self.assertLess(cue["angle_deg"]+cue["tolerance_deg"], 25)
        with self.assertRaisesRegex(ValueError, "clipped_stereo"):
            trial.suggest(p+[1200., 0., 0.], VGA, sample(p, VGA))


if __name__ == "__main__":
    try:
        unittest.main()
    finally:
        print(runtime.peak())
