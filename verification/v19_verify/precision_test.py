"""Analytic geometry and release vetoes, without a camera, archive or score table."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from dev_roll import cv2, np
from geometry_v11 import measure
from geometry_v11.joint import lines
from geometry_v11.optics import projective as pg
from geometry_v11.quality import slabs, static_review
from geometry_v11.v19 import refine
from geometry_v11.v19 import refine_pose, refine_roof


def scene(*, angle=.46, slant=.39, shift=.009):
    """Ray-cast a non-square-pixel stereo cuboid with a visible top and two walls."""
    cam = dict(fx=631., fy=622., cx=325., cy=238., baseline_mm=33., d_cx=.18)
    c, s = np.cos(slant), np.sin(slant)
    u, v = np.cos(angle), np.sin(angle)
    axis = np.array([[0., -c, -s], [u, -s*v, c*v], [-v, -s*u, c*u]])
    shape = pg.Pose(np.array([33., 18., 1272.]), axis, np.array([179., 284., 164.]), cam)
    vertices = shape.points()
    chart = SimpleNamespace(n=axis[0], h=-axis[0]@vertices[0], cam=cam)
    inside = lines.facing(vertices, cam)
    pix = lines.projection(vertices, cam)
    code = np.zeros((480, 640), "u2")
    valid = np.zeros_like(code, bool)
    eyes = [np.full(code.shape, 202, "u1") for _ in range(2)]
    for k, bit in enumerate(lines.BITS):
        if not inside[:, k].any():
            continue
        f = bit if inside[1, k] else 0
        a, b = lines.BITS[lines.BITS != bit]
        for eye, img in enumerate(eyes):
            polygon = pix[eye, f+np.array([0, a, a+b, b])]
            patch0 = np.zeros_like(img)
            cv2.fillConvexPoly(patch0, np.rint(32*polygon).astype("i"), 1, shift=5)
            img[patch0 != 0] = (153, 103, 44)[k]
            if eye == 0:
                y, x = np.nonzero(cv2.erode(patch0, np.ones((5, 5), "u1")))
                ray = np.c_[(x-cam["cx"])/cam["fx"], (y-cam["cy"])/cam["fy"], np.ones(len(x))]
                d = cam["fx"]*cam["baseline_mm"]*(ray@axis[k])/(vertices[f]@axis[k])
                code[y, x] = np.rint(64.*(d+cam["d_cx"])).astype("u2")
                valid[y, x] = True
    eyes = tuple(cv2.GaussianBlur(img, (7, 7), .93) for img in eyes)
    delta = np.r_[.66, -.43, .047, shift*axis[0], -.65, 1.7, -1.6]
    pose = shape.step(delta)
    seed = dict(measure.geometry(pose.side[[1, 2, 0]], pose.points(), cam), method="top")
    for a in (*eyes, code, valid):
        a.flags.writeable = False
    sys = slabs.preparation(chart, eyes, code, valid, seed, photometry=False)
    ev = SimpleNamespace(eyes=eyes, observed=(code, valid))
    state = SimpleNamespace(chart=chart, proposal=seed, evidence=ev, trace={}, zones=None)
    return state, sys, shape


class TestPrecision(unittest.TestCase):
    def test_invisible_lid_cannot_supply_a_height(self):
        state, _, shape = scene()
        # Lift the whole body until the camera centre lies below the roof.
        upper = shape.points()[1]@shape.axes[0]
        hidden = pg.Pose(shape.center+(12.-upper)*shape.axes[0], shape.axes,
                         shape.side, shape.cam)
        self.assertFalse(lines.facing(hidden.points(), hidden.cam)[1, 0])
        with self.assertRaisesRegex(ValueError, "occluded_lid"):
            refine_roof.inspect(state.evidence.eyes, hidden)

    def test_rear_does_not_move_observed_wall(self):
        # One measured wall and one roof. Provide two agreeing optical
        # readings of the far edge, then make the two eyes disagree.
        from dataclasses import replace
        _, _, true = scene(angle=.05)
        total = true.side.copy()
        total[1] -= 1.2
        pose = pg.Pose(true.center-.6*true.axes[1], true.axes, total, true.cam)
        points = true.points()
        u = np.linspace(.08, .92, 17)
        target = lines.projection((1.-u[:, None])*points[3]+u[:, None]*points[7], true.cam)
        rims = lines.Lines(np.tile([3, 7], (len(u), 1)), target, None, None, None, None)
        data = SimpleNamespace(counts=(10, 30, 0), index=[1, 0, 0])
        system = SimpleNamespace(data=data, groups=[rims])
        def objective(sys, q):
            return abs(q.side[1]-true.side[1])
        moved, meta = refine_roof.rear(system, pose, rims, objective)
        np.testing.assert_allclose(moved.points()[[0, 1, 4, 5]],
                                   pose.points()[[0, 1, 4, 5]], atol=1.e-8)
        self.assertAlmostEqual(moved.side[1], true.side[1], places=2)
        self.assertEqual(meta["estimates"], 2)
        bad = target.copy()
        bad[1, :, 1] += 2.
        with self.assertRaisesRegex(ValueError, "no_rim_consensus"):
            refine_roof.rear(system, pose, replace(rims, target=bad), objective)

    def test_additional_step_is_measured_from_first_seed(self):
        _, sys, _ = scene()
        first = sys.seed
        # Two successive movements below 4 px do not make a 5 px total legal.
        candidate = first.step(np.r_[5., np.zeros(8)])
        with self.assertRaisesRegex(ValueError, "outside_local_basin"):
            refine._admit(sys, candidate, {}, {})

    def test_merged_transition_has_one_shared_height(self):
        # Simulate two overlapping blurred steps; at all column positions
        # the two transitions share the same displacement.
        from scipy.special import ndtr
        moves = np.arange(-4., 4.01, .125)
        arm = np.linspace(-.45, .45, 31)[None, None, :]+np.array([0., .1])[:, None, None]
        far = arm-moves[None, :, None]
        near = far+1.9
        col = np.broadcast_to(np.arange(-9, 10), (2, 31, 19))
        above = ndtr(far[:, -17, :, None]-col)
        below = ndtr(col-near[:, -17, :, None])
        dark = 84.*above+66.*below
        values = dark+187.*(1.-above-below)
        samples = (moves, near, far, col, values, 1.)
        shift, fraction, gain = refine_roof._profile(samples, 1.)
        self.assertEqual(shift, 2.)
        self.assertGreater(fraction, .9)
        self.assertGreater(gain, 0.)
        for bad in (np.full_like(values, 55.), 84.*above+66.*(1.-above),
                    np.stack([values[0], np.roll(values[1], 2, axis=-1)])):
            with self.assertRaises(ValueError):
                refine_roof._profile((*samples[:4], bad, 1.), 1.)

    def test_vanishing_requires_all_three_directions(self):
        from dataclasses import replace
        state, system, truth = scene()
        rims = refine._ridges(state.evidence.eyes, system.seed.points(), truth.cam)
        keep = np.bitwise_xor(*rims.edges.T) != 2
        one_wall = replace(rims, edges=rims.edges[keep], spread=rims.spread[keep],
                           target=rims.target[:, keep])
        with self.assertRaisesRegex(ValueError, "unobserved_vanishing_direction"):
            refine_pose.direction(system, one_wall)

    def test_moments_match_explicit_stereo_jacobian(self):
        state, sys, truth = scene()
        rims = refine._ridges(state.evidence.eyes, sys.seed.points(), truth.cam)
        system = refine._Edges(sys.groups, rims)
        p, g, _ = truth.differential()
        uv, du = pg.optical(truth.cam, p, g)
        free = np.eye(9)[:, [0, 2, 3, 4, 5, 6]]
        cost, h, rhs = system.normal(uv, du, free)
        reference = 0.
        expected = np.zeros_like(h)
        gradient = np.zeros_like(rhs)
        for group in [*sys.groups, rims]:
            r, j = pg.strokes(group, uv, du)
            w = np.tile(group.spread**-2, 2)/(1 if group is rims else len(sys.groups))
            radius = np.hypot(1., r.ravel()/.62)
            reference += .62**2*(w@(radius-1.))
            m = j.reshape(-1, 9)@free
            expected += (m.T*(w/radius))@m
            gradient += (m.T*(w/radius))@r.ravel()
        np.testing.assert_allclose(cost, reference, rtol=1.e-12)
        np.testing.assert_allclose(h, expected, atol=1.e-8, rtol=1.e-11)
        np.testing.assert_allclose(rhs, gradient, atol=1.e-8, rtol=1.e-11)

    def test_contact_keeps_observed_angles(self):
        state, sys, truth = scene()
        pose = pg.Pose.read(truth.points()*1.002, truth.cam)
        rims = refine._ridges(state.evidence.eyes, sys.seed.points(), truth.cam)
        for change_height in (False, True):
            candidate = refine._contact(sys, pose, rims, height=change_height)
            gap = candidate.points()[::2].mean(0)@sys.chart.n+sys.chart.h
            self.assertLess(abs(gap), .01)
            start = 1 if change_height else 0
            np.testing.assert_allclose(candidate.side[start:]/candidate.center[2],
                                       pose.side[start:]/pose.center[2], atol=1.e-10)
            self.assertAlmostEqual(candidate.center[1]/candidate.center[2],
                                   pose.center[1]/pose.center[2], places=10)

    def test_weak_or_inconsistent_floor(self):
        state, sys, truth = scene()
        eyes = state.evidence.eyes
        pose = pg.Pose.read(truth.points()*1.002, truth.cam)
        with patch.object(refine, "_contact", side_effect=AssertionError("unsupported contact")):
            sys.data.counts = (50, 7, 42)
            self.assertEqual([kind for _, _, kind in refine._alternatives(sys, pose, eyes, None)],
                             ["none"])
            sys.data.counts = (50, 42, 42)
            sys.chart.h -= 50.
            self.assertEqual([kind for _, _, kind in refine._alternatives(sys, pose, eyes, None)],
                             ["none"])

    def test_a_dark_band_in_only_one_eye_is_not_ground(self):
        state, sys, truth = scene()
        bright = np.full_like(state.evidence.eyes[1], 202)
        pose = pg.Pose.read(truth.points()*.998, truth.cam)
        with self.assertRaises(ValueError):
            refine._floor_seam((state.evidence.eyes[0], bright), pose, sys)

    def test_real_stereo_residual(self):
        for angle in (.46, -.58):
            with self.subTest(angle=angle):
                state, sys, true_pose = scene(angle=angle)
                out, proof = refine._candidate(sys, state.evidence.eyes)
                pose = pg.Pose.read(out["corners"], state.chart.cam)
                self.assertLess(proof["objective"][1], proof["objective"][0])
                self.assertLessEqual(proof["contour_shift_px"], 4.)
                self.assertLessEqual(proof["after"], min(.28, proof["before"]+.045))
                self.assertLessEqual(max(abs(np.log(pose.side/sys.seed.side))), np.log(1.08))
                self.assertLess(np.linalg.norm(pose.side-true_pose.side),
                                np.linalg.norm(sys.seed.side-true_pose.side))
                np.testing.assert_allclose(pose.axes[0], sys.seed.axes[0], atol=1.e-8)
                self.assertFalse(out["accuracy_verified"])
                self.assertTrue(all(not a.flags.writeable for a in state.evidence.observed))

    def test_single_face_cannot_create_depth(self):
        state, sys, _ = scene()
        sys.data.counts = (0, sys.data.counts[1], 0)
        with self.assertRaisesRegex(ValueError, "few_supported_planes"):
            refine._candidate(sys, state.evidence.eyes)
        with self.assertRaisesRegex(ValueError, "few_supported_planes"):
            static_review.evaluate(sys)

    def test_floor_is_not_assumed(self):
        state, sys, _ = scene()
        state.trace["floor_observed"] = False
        out = refine.review(state, ())
        self.assertFalse(out["review"]["applied"])
        self.assertEqual(out["corners"], state.proposal["corners"])
        sys.chart.n = np.roll(sys.chart.n, 1)
        with self.assertRaisesRegex(ValueError, "conflicting_upright"):
            refine._candidate(sys, state.evidence.eyes)

    def test_missing_eye_or_flat_intensity(self):
        state, sys, _ = scene()
        eyes = state.evidence.eyes
        with self.assertRaisesRegex(ValueError, "unresolved_ridges"):
            refine._ridges((eyes[0], np.zeros_like(eyes[1])), sys.seed.points(), sys.seed.cam)

    def test_visibility_veto_propagates(self):
        state, _, _ = scene()
        with patch.object(refine.visibility, "check", side_effect=ValueError("occluded")):
            with self.assertRaisesRegex(ValueError, "occluded"):
                refine.review(state, ())


if __name__ == "__main__":
    unittest.main()
