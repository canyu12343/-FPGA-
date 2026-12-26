"""Synthetic checks for the angular-fit algebra. No user images or sockets."""
import unittest

import dev_roll as d
import shape_model as model
from geometry_v11.joint import lines, bundle
from geometry_v11.optics import projective as pg
from udp_contest_v9 import DTYPE

np = d.np


def scene(depth, yaw, polarity, loc=0.):
    cam = dict(fx=631., fy=617., cx=312., cy=237., d_cx=.375, baseline_mm=30.4)
    pitch = .20
    c, s = np.cos(pitch), np.sin(pitch)
    base = np.array([[0., -c, -s], [polarity, 0., 0.], [0., -s, c]])
    angle = np.deg2rad(yaw)
    base = model.turn(base, angle)
    center = np.array([cam["baseline_mm"]*.5+loc, depth*.03, depth])
    pose = pg.Pose(center, base, np.array([136., 266., 125.]), cam)
    return pose


def records(pose):
    uv = lines.projection(pose.points(), pose.cam)
    result = []
    for a, b, _ in lines.visible(pose.points(), pose.cam):
        p = np.cross(np.c_[uv[:, a], np.ones(2)], np.c_[uv[:, b], np.ones(2)])
        p /= np.linalg.norm(p[:, :2], axis=1)[:, None]
        result.append(((a, b), p, .25))
    return result


def cells(pose):
    cam = pose.cam
    plane = lines.facing(pose.points(), cam)
    index = np.where(plane[1], lines.BITS, 0)
    counts = [0, 0, 0]
    cells = []
    for k in np.flatnonzero(np.any(plane, axis=0)):
        for i in (-.3, -.1, .1, .3):
            delta = np.ones(3)*i
            delta[k] = .5 if plane[1, k] else -.5
            point = pose.center+(delta*pose.side)@pose.axes
            ray = point/point[2]
            cells.append([*ray, k, cam["fx"]*cam["baseline_mm"]/point[2]])
            counts[k] += 1
    values = np.array(cells)
    return bundle.Interior(index, values[:, :4], values[:, 4], np.ones(len(values)), tuple(counts))


class TestShape(unittest.TestCase):
    def test_stereo_exact(self):
        for z in (500., 948., 2000., 2997.):
            for sign in (-1, 1):
                for angle in (-26.25, 0., 35.13):
                    subject = scene(z, angle, sign, z*.02)
                    observation = model.Planes.from_edges(records(subject), subject.cam)
                    measured = observation.fit(model.turn(subject.axes, -.132))
                    pose, box, info = model.reconstruct(measured, cells(subject), subject.cam)
                    np.testing.assert_allclose(pose.points(), subject.points(), atol=1.e-7)
                    self.assertLess(abs(info["optical_disparity"]-info["native_disparity"]), 1.e-7)
                    self.assertLess(abs(info["yaw_deg"]-np.rad2deg(.132)), 1.e-6)
                    radius = np.linalg.norm(subject.center-[subject.cam["baseline_mm"]*.5, 0., 0.])
                    self.assertLess(abs(box["rig_range_mm"]-radius), 1.e-7)
                    self.assertFalse(box["accuracy_verified"])

    def test_finite_differences(self):
        pose = scene(1250., 26., 1, 27.)
        obs = model.Planes.from_edges(records(pose), pose.cam)
        base = model.turn(pose.axes, -.1)
        state = np.r_[obs.fit(base).p, .11]
        state[:2] += [.017, -.02]

        def evaluate(z):
            return obs.linearize(base, z[-1], z[:6])

        j = evaluate(state)[2]
        eps = 1.e-5
        check = np.column_stack([(evaluate(state+v)[1]-evaluate(state-v)[1])/(2.*eps)
                                  for v in np.eye(len(state))*eps])
        np.testing.assert_allclose(j, check, rtol=3.e-6, atol=2.e-7)

    def test_zero_parallax_rejected(self):
        pose = scene(1260., 33., 1)
        fake = [(ends, np.tile(n[0], (2, 1)), sig) for ends, n, sig in records(pose)]
        with self.assertRaises(ValueError):
            model.Planes.from_edges(fake, dict(pose.cam, d_cx=0.)).fit(pose.axes)

    def test_rank_deficient(self):
        pose = scene(1260., 25., 1)
        single = [records(pose)[0]]*7
        with self.assertRaises(ValueError):
            model.Planes.from_edges(single, pose.cam).fit(pose.axes)

    def test_disagreement(self):
        pose = scene(850., 29., 1)
        fit = model.Planes.from_edges(records(pose), pose.cam).fit(pose.axes)
        bad = cells(pose)
        bad.code *= 1.7
        with self.assertRaisesRegex(ValueError, "optical_native_disagree"):
            model.reconstruct(fit, bad, pose.cam)

    def test_scale_invariance(self):
        pose = scene(1040., 13., -1, -71.)
        for k in (.96, 1., 1.04):
            m = pose.cam["baseline_mm"]*.5
            changed = pg.Pose((pose.center-[m, 0., 0.])*k+[m, 0., 0.],
                              pose.axes, pose.side*k, pose.cam)
            fit = model.Planes.from_edges(records(changed), pose.cam).fit(pose.axes)
            self.assertAlmostEqual(fit.diagnostic()["angular_volume"],
                                   np.prod(pose.side)/np.linalg.norm(pose.center-[m, 0., 0.])**3,
                                   places=12)

    def test_dark(self):
        for channel in ("raw_left", "raw_right"):
            one = np.zeros((480, 640), DTYPE)
            one["raw_left"] = one["raw_right"] = 120
            one[channel] = 3
            one["disp_q"], one["conf"] = 1300, 195
            one.flags.writeable = False
            with self.assertRaisesRegex(ValueError, "poor_signal"):
                model.signal([one]*8)


if __name__ == "__main__":
    unittest.main()
