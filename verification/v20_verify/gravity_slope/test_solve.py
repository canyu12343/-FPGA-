"""Analytical controls. No camera files, cached observations or scoring IO."""
import unittest

import numpy as np

from .solve import plane, solve, vertical


CAM = dict(width=1280, height=720, cx=633., cy=351., fx=810., fy=840.,
           d_cx=5.25, baseline_mm=72.)
R, Z, B = .02, .37, 36.


def patches(offset):
    # A distinct nominal affine plane for the fixed-midpoint optical search.
    u, v = np.meshgrid(np.arange(144, 1200, 96), np.arange(368, 689, 32))
    u, v = u.ravel(), v.ravel()
    x, y = (u-CAM["cx"])/CAM["fx"], (v-CAM["cy"])/CAM["fy"]
    q0 = CAM["d_cx"]+.5*x+36.3*y+13.24
    dq = (CAM["d_cx"]+B*(R*x+y+Z)+offset-q0)/(1.-.5*B*R/CAM["fx"])
    return np.c_[u+.5*dq, v, q0+dq]


def edges(stop, eye, *, roll=R, z=Z, span=460., width=.45):
    # Vertical rays through (k,0,1) with direction (roll,1,z).
    out = []
    y = np.linspace(115., 115.+span, 25)
    v = (y-CAM["cy"])/CAM["fy"]
    for k in np.array([-width, 0., width])+.01*stop-.06*eye:
        x = CAM["cx"]-eye*CAM["d_cx"]+CAM["fx"]*(k+(roll-k*z)*v)
        out.append((np.c_[x, y], np.linspace(.85, 1.25, len(x))))
    return out


def observations(offset=.16, **kw):
    floors = [[patches(offset) for _ in range(3)] for _ in range(2)]
    lines = [[[edges(i, eye, **kw) for eye in range(2)] for i in range(3)]
             for _ in range(2)]
    return floors, lines


class Gravity(unittest.TestCase):
    def reject(self, f, l, reason):
        a = solve(CAM, f, l)
        self.assertIsNone(a["candidate"])
        self.assertEqual(a["reason"], reason)

    def test_signed_intercept_and_anisotropic_camera(self):
        for offset in (-.17, 0., .16):
            f, l = observations(offset)
            a = solve(CAM, f, l)
            self.assertEqual(a["reason"], "ok")
            self.assertFalse(a["metric_authorized"] or a["publishable"])
            self.assertEqual(len(a["checks"]), 12)
            self.assertEqual(a["checks"]["train"]["floor"]["n"], len(f[0][0]))
            g = np.array([R, 1., Z])
            c = a["candidate"]
            np.testing.assert_allclose(c["up"], -g/np.linalg.norm(g), atol=1.e-11)
            self.assertAlmostEqual(c["offset_px"], offset)
            self.assertAlmostEqual(c["height_mm"],
                                   CAM["fx"]*CAM["baseline_mm"]/(B*np.linalg.norm(g)))
            self.assertGreater(c["sigma_px"], 0.)
            for eye in (0, 1):
                v = vertical(CAM, [s[eye] for s in l[0]], eye)
                np.testing.assert_allclose(v.beta, [R, Z], atol=1.e-11)

    def test_no_held_reweighting(self):
        f, l = observations()
        for sites in f[1]:
            sites[:, 2] += .025
        self.assertAlmostEqual(solve(CAM, f, l)["candidate"]["offset_px"], .16)
        f[1][2][:, 2] += .14
        self.reject(f, l, "regional_drift")

    def test_geometric_failures(self):
        self.reject(*observations(span=24.), "weak_offset")
        self.reject(*observations(roll=.06), "roll_conflict")
        f, l = observations()
        l[1] = [[pair[0], edges(i, 1, z=Z+.006)] for i, pair in enumerate(l[1])]
        self.reject(f, l, "offset_drift")

    def test_leave_one_stop(self):
        f, l = observations()
        for i in (1, 2):
            l[0][i] = [edges(0, eye, width=.003) for eye in range(2)]
        a = solve(CAM, f, l)
        self.assertEqual(a["failed_at"], "train_drop0")
        self.assertEqual(a["reason"], "vertical_condition")

    def test_unsupported_spatial_split(self):
        f, l = observations()
        for i, sites in enumerate(f[1]):
            parity = np.sum(np.rint(sites[:, :2]).astype(int)//32, axis=1)%2
            f[1][i] = sites[parity == 0]
        self.reject(f, l, "floor_support")

    def test_rank_and_duplicate_support(self):
        x = np.arange(200, 1000, 20)
        with self.assertRaisesRegex(ValueError, "floor_rank"):
            plane(CAM, [np.c_[x, 200+x/2, np.full(len(x), 25.)]])
        with self.assertRaisesRegex(ValueError, "vertical_rank"):
            vertical(CAM, [edges(0, 0, width=0.)])
        with self.assertRaisesRegex(ValueError, "duplicate_floor"):
            plane(CAM, [np.vstack([patches(.1)]*2)])
