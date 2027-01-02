"""Boundary, information and metric invariants. Generated data only."""
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'software/host_pc'))
from geometry_v11.panels import Rejected
from geometry_v11.v21 import transfer as trial


class Transfer(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(419)
        self.w = rng.uniform(.1, 3., 41)
        self.g = rng.integers(0, 3, len(self.w))
        self.rows = rng.normal(size=(len(self.w), 9))

    def test_matches_dense_schur(self):
        g, w, data = self.g, self.w, self.rows
        var = {0: 0., 1: .032, 2: .04}
        a = np.eye(3)[g]
        cov = np.diag(1./w**2) + a @ np.diag(list(var.values())) @ a.T
        full = data.T @ np.linalg.solve(cov, data)
        j = trial.whitening(data, w, g, var)
        np.testing.assert_allclose(j.T @ j, full, atol=1e-11)

    def test_limits(self):
        args = self.rows, self.w, self.g
        for variance, reference in [(0., 'absolute'), (1.e28, 'slope')]:
            actual = trial.whitening(*args, {k: variance for k in range(3)})
            expected = trial.face_information.profile(self.rows, self.g, self.w, reference)
            np.testing.assert_allclose(actual, expected, atol=1e-12)

    def test_common_offset_reduces_one_direction(self):
        g = np.zeros(41, int)
        j = trial.whitening(self.rows, self.w, g, {0: .2})
        origin = self.w[:, None] * self.rows
        difference = origin.T @ origin - j.T @ j
        self.assertEqual(np.linalg.matrix_rank(difference, tol=1e-7), 1)
        self.assertGreater(np.linalg.eigvalsh(difference).min(), -1.e-9)

    def test_variance_correction(self):
        r = np.full(100, .2)
        self.assertAlmostEqual(trial.offsets(r, np.ones(100), np.zeros(100, int))[0], .03)
        r[50:] *= -1.
        self.assertEqual(trial.offsets(r, np.ones(100), np.zeros(100, int))[0], 0.)
        q = trial.offsets(r, np.ones(100), (r < 0.).astype(int))
        self.assertAlmostEqual(q[0], .02)
        self.assertAlmostEqual(q[1], .02)

    def test_no_chain_through_middle(self):
        chain = {0: {1}, 1: {0, 2}, 2: {1}}
        with self.assertRaises(Rejected):
            trial.combine(1, chain, {}, {}, {}, 'common')
        chain[0].add(2)
        with self.assertRaises(Rejected):
            trial.combine(1, chain, {}, {}, {}, 'common')

    def test_corrupt_input(self):
        for var in ({0:.1}, {0:.1,1:-1.,2:.1}, {0:1.,1:float('nan'),2:.1}):
            with self.assertRaises(Rejected):
                trial.whitening(self.rows, self.w, self.g, var)

    def test_fixed_lengths_and_observed_contact(self):
        cam = dict(cx=321., cy=239., fx=613., fy=613., d_cx=.3, baseline_mm=30.)
        n, u = np.array([0., -.96, -.28]), np.array([1., 0., 0.])
        v = np.cross(n, u)
        axes = np.array([n, .8*u+.6*v, -.6*u+.8*v])
        model = trial.Pose(np.array([10., 30., 900.]), axes, np.array([130., 210., 110.]))
        alt = trial.Pose(model.center+np.array([.5,.2,-1.]), axes, np.array([131., 208., 109.]))
        h = -(alt.xyz[::2] @ n).mean() + 1.
        for mode in ('ray', 'contact'):
            p = trial.place(model.model(cam), alt, cam, n, h, mode)
            np.testing.assert_array_equal(p.spans, alt.spans)
            if mode == 'ray':
                np.testing.assert_allclose(p.center, model.center)
            else:
                np.testing.assert_allclose(p.xyz[::2] @ n, -h, atol=1.e-7)
                mid = np.array([15., 0., 0.])
                np.testing.assert_allclose(np.cross(p.center-mid, model.center-mid), 0., atol=1.e-8)


if __name__ == '__main__':
    unittest.main(verbosity=2)
