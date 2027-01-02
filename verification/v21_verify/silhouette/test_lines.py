"""Algebraic invariants using nonzero principal offset and non-square pixels."""
from pathlib import Path
import unittest
import sys
import numpy as np
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'software/host_pc'))
from geometry_v11.v21.silhouette import Camera, Pose, segments, lines
from geometry_v11.v21.support_fit.kinematic import COEF


class Lines(unittest.TestCase):
    def setUp(self):
        n = np.array([0., -.96, -.28])
        u = np.array([1., 0., 0.])
        v = np.cross(n, u)
        axes = np.array([n, .8*u+.6*v, -.6*u+.8*v])
        self.cam = dict(cx=321., cy=235., fx=620., fy=597., d_cx=2.8, baseline_mm=30.2)
        self.start = Pose(np.array([66., -23., 935.]), axes, np.array([175., 230., 115.]))
        self.rig = Camera(self.cam, self.start)
        self.angle = -.086
        self.truth = Pose(np.array([71., -19., 910.]), self.rig.orientation(self.angle),
                          np.array([170., 244., 133.]))

    def test_coordinates(self):
        for pose, yaw in [(self.start, 0.), (self.truth, self.angle)]:
            p = self.rig.encode(pose)
            np.testing.assert_allclose(self.rig.decode(p, yaw).xyz, pose.xyz, atol=1e-9)

    def test_endpoints(self):
        obs = []
        for eye, uv in enumerate(lines.projection(self.truth.xyz, self.cam)):
            for a, b in lines.TRANSITIONS:
                delta = uv[b] - uv[a]
                norm = delta[::-1]*[-1., 1.]/np.linalg.norm(delta)
                for i in (a, b):
                    obs.append((i, eye, norm, (uv[a]+uv[b])*.5, 1.))
        data = segments.Observations(*(np.array(x) for x in zip(*obs)))
        a, b = self.rig.line_rows(data, self.truth.axes)
        np.testing.assert_allclose(a @ self.rig.encode(self.truth), b, atol=1e-10)
        np.testing.assert_allclose(np.linalg.lstsq(a, b, rcond=None)[0],
                                   self.rig.encode(self.truth), atol=1e-9)

    def test_plane_samples(self):
        for face in (np.zeros(3, int), lines.BITS):
            axis = np.repeat(np.arange(3), 5)
            z = np.random.default_rng(3).uniform(-.44, .44, size=(15, 3))
            z[np.arange(15), axis] = COEF[face[axis], axis]
            xyz = self.truth.center + (z*self.truth.spans) @ self.truth.axes
            rays = np.c_[xyz/xyz[:, 2, None], axis]
            measured = self.cam['fx']*self.cam['baseline_mm']/xyz[:, 2]
            samples = SimpleNamespace(ray=rays, code=measured, index=face)
            a, b = self.rig.depth_rows(samples, self.truth.axes)
            np.testing.assert_allclose(a @ self.rig.encode(self.truth), b, atol=1e-10)

    def test_subpixel_straight_edge_and_blank(self):
        p = np.array([[0., 0.], [120., 0.]])
        t = np.linspace(.07, .93, 45)
        step = np.arange(-12, 13)[None, :] - np.linspace(-3., 3., 45)[:, None]
        img = 80. + 50.*np.tanh(step)
        _, ends, weight = segments.candidate(img, p, t, 9, True)
        np.testing.assert_allclose(ends[:, 1], [-3./.86, 3./.86], atol=.12)
        self.assertGreater(weight, .1)
        self.assertIsNone(segments.candidate(np.ones_like(img), p, t, 9, True))


if __name__ == '__main__':
    unittest.main(verbosity=2)
