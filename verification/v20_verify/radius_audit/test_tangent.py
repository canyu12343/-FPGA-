"""Analytic checks only. Run through audit.py --test for the resource guard."""
import unittest
import numpy as np
import simulation as sim
import tangent as t


class AnalyticTests(unittest.TestCase):
    def test_independent_exact_derivatives(self):
        h = 1.e-5
        for yaw in (.58, -.63):
            box = sim.nominal(yaw, 825., -12.)
            # Roll the entire nominal basis to avoid a special upright image.
            c, s = np.cos(.14), np.sin(.14)
            roll = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
            box = t.Pose(roll@box.center, box.axes@roll.T, box.span)
            cam = sim.camera()
            nominal = t.rays(box, cam)
            analytic = t.design(nominal)
            self.assertEqual(analytic.shape, (4, 8))
            def delta(**kwargs):
                return sim.observe(box, cam, nominal, **kwargs)
            np.testing.assert_allclose(delta(), 0., atol=1.e-9)
            numerical = [(delta(radius=h)-delta())/h]
            for perturb in (lambda d: dict(widths=(d, 0.)), lambda d: dict(widths=(0., d)),
                            lambda d: dict(bias=d), lambda d: dict(cx=d),
                            lambda d: dict(translation=(d, 0.)), lambda d: dict(translation=(0., d)),
                            lambda d: dict(yaw=d)):
                numerical.append((delta(**perturb(h))-delta(**perturb(-h)))/(2.*h))
            np.testing.assert_allclose(analytic, np.column_stack(numerical), atol=3.e-6, rtol=1.e-6)
            self.assertTrue((analytic[:, 0] <= 1.e-10).all())

    def test_corner_order_and_bad_geometry(self):
        p = sim.nominal(.58, 840.)
        bits = (np.arange(8)[:, None] & [1, 2, 4]) != 0
        xyz = p.center+((bits-.5)*[124., *p.span])@p.axes
        reconstructed = t.pose(xyz)
        np.testing.assert_allclose(reconstructed.axes, p.axes, atol=1.e-10)
        np.testing.assert_allclose(reconstructed.span, p.span)
        xyz[7, 0] += 1.
        with self.assertRaisesRegex(ValueError, 'not_rectangular'):
            t.pose(xyz)

    def test_fixed_sampling_scale_is_exactly_confounded(self):
        theta = np.array([.12, .41, .92, 1.25])
        a, b = np.cos(theta), np.sin(theta)
        x = np.zeros((4, 8))
        x[:, 0], x[:, 1], x[:, 2], x[:, 3] = 1.-a-b, a*.5, b*.5, 1.
        self.assertIsNotNone(t.bound([x], 'spans')['min_radius_mm'])
        self.assertIsNone(t.bound([x], 'spans_out')['min_radius_mm'])
        self.assertFalse(t.bound([x], 'spans_out')['full_rank'])

    def test_tangent_row_and_fixed_camera_shift_are_distinct(self):
        rows = t.rays(sim.nominal(.49, 880.), sim.camera())
        x = t.design(rows)
        self.assertTrue((x[:, 3] == 1.).all())
        self.assertTrue((x[:2, 4] == 0.).all())
        self.assertLess(np.prod(x[2:, 4]), 0.)
        np.testing.assert_array_equal(t.design(rows, swap=True)[:, [2, 1]], x[:, [1, 2]])

    def test_pose_elimination_and_rank(self):
        mats, _ = sim.fixture('sharp')
        for mat in mats:
            y = mat[:, 5:]@np.array([.1, -.5, .002])
            residual = t._local(mat, 'spans_pose_out_cx', y)
            np.testing.assert_allclose(residual[:, -1], 0., atol=1.e-10)
        # Three independent local nuisance axes per pose leave at most
        # three directions for four shared coefficients in these views.
        selected = mats[1:4]
        self.assertTrue(all(np.linalg.matrix_rank(m[:, 5:]) == 3 for m in selected))
        self.assertFalse(t.bound(selected, 'spans_pose_out')['full_rank'])

    def test_more_nuisance_cannot_improve_radius_strength(self):
        mats, _ = sim.fixture('mixed')
        for path in (('known', 'spans', 'spans_out', 'spans_out_cx', 'spans_pose_out_cx'),
                     ('known', 'spans', 'spans_pose', 'spans_pose_out', 'spans_pose_out_cx')):
            sequence = [t.bound(mats, mode)['px_per_mm'] for mode in path]
            self.assertTrue((np.diff(sequence) < 1.e-8).all())

    def test_design_has_no_truth_fields(self):
        basis, ref = sim.fixture('sharp')
        perturbed, y = sim.fixture('mixed_noisy')
        for a, b in zip(basis, perturbed, strict=True):
            np.testing.assert_array_equal(a, b)
        self.assertGreater(np.linalg.norm(np.asarray(y)-np.asarray(ref)), .1)
        for name in ('sharp', 'right_cx', 'edge_bias'):
            x, y = sim.fixture(name)
            for free in (True, False):
                self.assertFalse(t.challenge(x, y, pose_free=free)['accepted'])

    def test_nonlinear_circle_control(self):
        # Independent exact ray generation; only the nominal design enters
        # least squares. This checks a signed local derivative, not power.
        x, y = sim.fixture('rounded')
        design = np.vstack(x)
        fitted = t._fit(design[:, :5], np.concatenate(y))
        self.assertLess(abs(float(fitted[0])-2.), .25)

    def test_algebraic_positive_and_counterexample(self):
        # Algebraic fixture only. Unlike the physical simulation, exact
        # linear equations are intentional here for the acceptance guard.
        m, _ = sim.fixture('sharp', factor=100.)
        y = [x[:, 0]*2.+x[:, 3]*.10-x[:, 4]*.15 for x in m]
        good = t.challenge(m, y, pose_free=False)
        self.assertTrue(good['accepted'])
        self.assertEqual(good['held'], len(m))
        # If this visit is omitted the sharp control predicts it exactly.
        # A radius cannot win all omitted visits, even with a good global fit.
        sharp = [1, 2, 4]
        null = t._fit(np.vstack(m[1:])[:, sharp], np.concatenate(y[1:]))
        y[0] = m[0][:, sharp]@null
        self.assertFalse(t.challenge(m, y, pose_free=False)['accepted'])

    def test_invalid_lines_and_incomplete_groups(self):
        m, y = sim.fixture('sharp')
        short = [m[0][:2], *m[1:]]
        with self.assertRaisesRegex(ValueError, 'missing_silhouette'):
            t.challenge(short, [y[0][:2], *y[1:]], pose_free=False)
        with self.assertRaisesRegex(ValueError, 'incomplete_group'):
            t.challenge(m[:2], y[:2], pose_free=False)
        with self.assertRaisesRegex(ValueError, 'wrong_observations'):
            t.challenge(m, [np.full(4, np.nan), *y[1:]], pose_free=True)
