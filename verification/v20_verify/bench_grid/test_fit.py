"""Analytic board controls, with no image, data, or calibration file dependency."""
import unittest

import numpy as np

from .fit import fit, _project


CAM = dict(width=1280, height=720, cx=634., cy=345., fx=940., fy=923.,
           d_cx=3.75, baseline_mm=90.)
PITCH = np.array([24.7, 25.1])
DOWN = np.array([.04, .90, .44])
DOWN /= np.linalg.norm(DOWN)
HEIGHT = 600.


def scene(offset=.18):
    # Independent construction from three arbitrary physical X,Z centres.
    x = np.cross(DOWN, [0., 0., 1.])
    x /= np.linalg.norm(x)
    y = np.cross(DOWN, x)
    columns, rows = np.meshgrid(np.arange(9)-4., np.arange(6)-2.5)
    boards = []
    for cx, cz, theta, sign in ((-315., 1060., .31, 1.), (10., 1260., -.23, -1.),
                                (335., 1120., .16, 1.)):
        cy = (HEIGHT-DOWN[0]*cx-DOWN[2]*cz)/DOWN[1]
        col = np.cos(theta)*x+np.sin(theta)*y
        row = sign*np.cross(DOWN, col)
        xyz = ([cx, cy, cz] + columns.reshape(-1, 1)*PITCH[0]*col
               + rows.reshape(-1, 1)*PITCH[1]*row)
        uv = xyz[:, :2]/xyz[:, 2:]*[CAM["fx"], CAM["fy"]]+[CAM["cx"], CAM["cy"]]
        right = uv.copy()
        right[:, 0] -= CAM["fx"]*CAM["baseline_mm"]/xyz[:, 2]+CAM["d_cx"]+offset
        boards.append([uv, right])
    return np.array([boards, boards])


def estimate(corners, pitch=PITCH, sigma=(.003, .004)):
    return fit(CAM, corners, pitch, pitch_sigma_mm=sigma, point_sigma_px=.06)


class BoardFit(unittest.TestCase):
    def test_signed_geometry_and_independent_checks(self):
        for shift in (-.21, .0, .18):
            a = estimate(scene(shift).reshape(2, 3, 2, 6, 9, 2))
            self.assertEqual(a["reason"], "ok")
            self.assertFalse(a["publishable"] or a["metric_authorized"])
            c = a["candidate"]
            np.testing.assert_allclose(c["up"], -DOWN, atol=1.e-7)
            self.assertAlmostEqual(c["height_mm"], HEIGHT, places=5)
            self.assertAlmostEqual(c["offset_px"], shift, places=6)
            checks = a["checks"]
            self.assertEqual(checks["train"]["rank"], 13)
            for i in range(3):
                self.assertEqual(checks["drop"+str(i)]["transfer"]["rank"], 3)
            for eye in ("left", "right"):
                self.assertEqual(checks[eye]["rank"], 12)

    def test_persistent_eye_bias_is_not_separable(self):
        obs = scene(.18)
        obs[:, :, 1, :, 0] += .21
        a = estimate(obs)
        self.assertAlmostEqual(a["candidate"]["offset_px"], -.03, places=6)
        u = a["uncertainty"]
        self.assertAlmostEqual(u["eye_jacobian"][3][2], -1., places=8)
        self.assertFalse(u["offset_within_0p10_px"])
        self.assertGreaterEqual(u["total"]["offset_px"], .10)

    def test_holdout_cannot_update_plane(self):
        obs = scene()
        obs[1, :, :, :, 0] += .025
        self.assertAlmostEqual(estimate(obs)["candidate"]["height_mm"], HEIGHT, places=5)
        obs[1, 2, 1, :, 1] += .22
        a = estimate(obs)
        self.assertEqual(a["failed_at"], "locked")
        self.assertIsNone(a["candidate"])

    def test_reject_repeats_and_bad_uncertainty(self):
        obs = scene()
        obs[:, 1] = obs[:, 0]
        self.assertEqual(estimate(obs)["reason"], "repeated_placement")
        self.assertEqual(estimate(scene(), sigma=(1., 1.))["reason"], "weak_plane")

    def test_projection_derivatives_including_print_pitches(self):
        state = np.array([.04, .46, 600., .18, -210., -800., .31, 85., -850., -.2,
                          *PITCH])
        hand = np.array([[1.], [-1.]])
        def project(a):
            return _project(CAM, a[-2:], a[:-2], hand)
        _, j = project(state)
        for i, value in enumerate(state):
            delta = np.zeros_like(state)
            delta[i] = max(abs(value), 1.)*1.e-6
            numerical = (project(state+delta)[0]-project(state-delta)[0])/(2.*delta[i])
            np.testing.assert_allclose(j[..., i], numerical, rtol=3.e-6, atol=1.e-6)
