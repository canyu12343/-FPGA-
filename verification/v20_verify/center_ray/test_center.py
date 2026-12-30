"""Analytic controls for the relative-rig experiment, no development stream."""
import unittest
from types import SimpleNamespace

from resources_e97 import start, room
if __name__ == "__main__":
    start()

import numpy as np
import rig
import refit
from geometry_v11.optics import projective as geo
from geometry_v11.optics import adjust, edgels
from geometry_v11.joint import bundle


CAM = dict(fx=517., fy=510., baseline_mm=63., cx=318., cy=244., d_cx=-2.25)
TRUE = rig.Rig.at([.0005, -.0007, .0003, -.002, .0015])


def pairs(model):
    rng = np.random.default_rng(263)
    rays = np.c_[rng.uniform(-.46, .46, (160, 2)), np.ones(160)]
    points = rays * rng.uniform(650., 4000., (160, 1))
    left = rays[:, :2] * [CAM["fx"], CAM["fy"]] + [CAM["cx"], CAM["cy"]]
    return np.stack([left, model.project(CAM, points)], axis=1)


class Check(unittest.TestCase):
    def test_recover_extrinsics(self):
        data = pairs(TRUE)
        fit = rig.crossfit(np.split(data, 8), CAM)
        self.assertTrue(fit.reduced)
        np.testing.assert_allclose(fit.model.rotation, TRUE.rotation, atol=1.e-8)
        np.testing.assert_allclose(fit.model.direction, TRUE.direction, atol=1.e-8)

    def test_horizontal_principal_drift_invisible(self):
        data = pairs(rig.NOMINAL)
        data[:, 1, 0] += .4
        result = rig.crossfit(np.split(data, 8), CAM)
        np.testing.assert_allclose(result.model.rotation, np.eye(3), atol=1.e-10)
        self.assertFalse(result.reduced)

    def test_coplanar_rank(self):
        data = pairs(rig.NOMINAL)
        data[:, 1, 0] = data[:, 0, 0] - 21.
        with self.assertRaisesRegex(ValueError, "unobservable_rig"):
            rig.fit(np.split(data, 8), CAM)

    def test_oblique_single_homography(self):
        data = pairs(rig.NOMINAL)
        left = rig.rays(data, CAM)[:, 0]
        point = left * (1.e3 / (left @ np.array([.15, -.23, 1.])))[:, None]
        data[:, 1] = TRUE.project(CAM, point)
        with self.assertRaisesRegex(ValueError, "unobservable_rig"):
            rig.fit(np.split(data, 8), CAM)

    def test_outlying_row_matches(self):
        data = pairs(TRUE)
        data[::16, 1, 1] += .85
        model = rig.fit(np.split(data, 8), CAM)
        check = rig.rays(pairs(TRUE), CAM)
        self.assertLess(np.median(abs(rig.error(model, check, CAM))), .025)

    def test_no_target_information(self):
        with self.assertRaisesRegex(ValueError, "few_matches"):
            rig.crossfit([np.empty((0, 2, 2))] * 26, CAM)

    def test_sign_conflict(self):
        t = rig.Evidence(TRUE, (TRUE, TRUE), True)
        self.assertEqual(t.verdict(np.array([[.1], [-.01], [.1]])), "horizontal_disagreement")
        self.assertEqual(t.verdict(np.array([[.1], [.11], [.09]])), "supported")

    def test_projection_and_depth_jacobian(self):
        axes = np.array([[.1, -.99, .1], [.8, .05, -.6], [.6, .1, .8]])
        u, _, v = np.linalg.svd(axes)
        pose = geo.Pose(np.array([15., -20., 1600.]), u @ v, np.array([156., 210., 170.]), CAM)
        points = pose.points()
        chosen = np.array([0, 2, 4])
        rays = points[chosen] / points[chosen, 2:]
        obs = SimpleNamespace(index=chosen, ray=np.c_[rays, np.arange(3)], code=np.ones(3))

        def evaluate(p):
            args = p.differential()
            uv, g = refit.optical(TRUE, CAM, *args[:2])
            r, j = refit.native(TRUE, p, obs, *args)
            return np.r_[uv.ravel(), r], np.vstack([g.reshape(-1, 9), j])

        vector, jac = evaluate(pose)
        uv = vector[:-3].reshape(2, 8, 2)
        np.testing.assert_allclose(vector[-3:] + obs.code,
                                   uv[0, chosen, 0] - uv[1, chosen, 0] - CAM["d_cx"])
        eps = 1.e-6
        numeric = np.column_stack([(evaluate(pose.step(d))[0] - evaluate(pose.step(-d))[0])
                                   / (2. * eps) for d in np.eye(9) * eps])
        np.testing.assert_allclose(jac, numeric, atol=1.e-6)
        np.testing.assert_allclose(refit.transfer(pose, pose, pose).points(), points, atol=1.e-8)

    def test_nominal_consistency(self):
        pose = geo.Pose(np.array([24., 30., 1700.]), np.eye(3), np.array([220., 180., 360.]), CAM)
        obs = SimpleNamespace(index=np.array([0, 0, 0]), ray=np.array([[.02, .04, 1., 2.]]),
                              code=np.array([20.]))
        args = pose.differential()
        for trial, expected in [(refit.optical(rig.NOMINAL, CAM, *args[:2]), geo.optical(CAM, *args[:2])),
                                (refit.native(rig.NOMINAL, pose, obs, *args), geo.native(pose, obs, *args))]:
            for a, b in zip(trial, expected):
                np.testing.assert_allclose(a, b, atol=1.e-10)

    def test_metric_fit_uses_both_projected_edges_and_codes(self):
        c, s = np.cos(.59), np.sin(.59)
        axes = np.array([[0., -1., 0.], [c, 0., s], [-s, 0., c]])
        exact = geo.Pose(np.array([45., 110., 1450.]), axes, np.array([153., 256., 182.]), CAM)
        points = exact.points()
        observation = np.stack((geo.optical(CAM, points, exact.differential()[1])[0][0],
                                TRUE.project(CAM, points)))
        ends = np.array([(i, i + j) for j in (1, 2, 4) for i in range(8) if not i & j])
        edges = np.repeat(ends, 3, axis=0)
        f = np.tile([.18, .5, .82], len(ends))[:, None]
        target = observation[:, edges[:, 0]] * (1. - f) + observation[:, edges[:, 1]] * f
        stroke = edgels.Edges(edges, np.tile(np.arange(8)[:, None], (1, 2)), target,
                              np.full(len(edges), .5), np.ones(len(edges)), len(edges))
        ids = np.array([1, 0, 0])
        t = np.linspace(.15, .85, 7)
        xy = np.array(np.meshgrid(t, t)).reshape(2, -1).T
        xyz = np.vstack([points[k] + (xy * exact.side[[a, b]]) @ axes[[a, b]]
                         for k, (a, b) in zip(ids, ((1, 2), (0, 2), (0, 1)))])
        unit = xyz / xyz[:, 2:]
        code = CAM["fx"] * unit[:, 0] + CAM["cx"] - TRUE.project(CAM, xyz)[:, 0] - CAM["d_cx"]
        samples = bundle.Interior(ids, np.c_[unit, np.repeat(np.arange(3), len(t)**2)],
                                  code, np.full(len(code), 2.), (49, 49, 49))
        floor = SimpleNamespace(n=axes[0], h=-points[0] @ axes[0], cam=CAM)
        original = adjust.Packet(stroke, samples, floor)
        repaired = refit.WithRig(stroke, samples, floor, rig=TRUE)
        seed = exact.step(np.array([.05, -.03, .05, 0., 0., 0., .3, .1, -.15]))
        a = original.fit(seed)[0]
        b = repaired.fit(seed)[0]
        self.assertLess(np.linalg.norm(b.center - exact.center), np.linalg.norm(a.center - exact.center))
        self.assertLess(np.linalg.norm(b.side - exact.side), np.linalg.norm(a.side - exact.side))


if __name__ == "__main__":
    result = unittest.main(exit=False).result
    print(room(inside=True))
    raise SystemExit(not result.wasSuccessful())
