"""Test an extrinsic perturbation against both observed edges and native Q6.

The experimental and nominal fit use the same observations and regularizer.
Only their difference is transported to the original reviewed cuboid. The
official geometry stays in the registered left coordinate system throughout.
"""
from dataclasses import dataclass

import numpy as np

from geometry_v11 import measure
from geometry_v11.optics import adjust, projective as geo
from geometry_v11.panels import need
from geometry_v11.quality.bundle_views import Snapshot


def optical(rig, cam, points, jac):
    uv, duv = geo.optical(cam, points, jac)
    uv[1] = rig.project(cam, points)
    z = (points - rig.direction * cam["baseline_mm"]) @ rig.rotation[2]
    grad = rig.rotation @ jac
    offset = uv[1] - [cam["cx"] - cam["d_cx"], cam["cy"]]
    duv[1] = ((grad[:, :2] * np.array([cam["fx"], cam["fy"]])[:, None]
               - offset[:, :, None] * grad[:, 2:]) / z[:, None, None])
    return uv, duv


def native(rig, pose, obs, points, jac, dn):
    # Nominal projection yields d0=fx B/Z for each measured left ray.
    # With p=R(r-b*d0/fx), the predicted Q6 minus the principal offset
    # is fx*(r_x-p_x/p_z). No right row, depth or trust flag is rewritten.
    residual, derivative = geo.native(pose, obs, points, jac, dn)
    d0 = residual + obs.code
    fx = pose.cam["fx"]
    ray = obs.ray[:, :3]
    b = rig.rotation @ rig.direction
    p = ray @ rig.rotation.T - d0[:, None] * b / fx
    need(np.min(p[:, 2]) > 0., "bad_ray")
    normalized = p[:, 0] / p[:, 2]
    gain = (b[0] - normalized * b[2]) / p[:, 2]
    return fx * (ray[:, 0] - normalized) - obs.code, derivative * gain[:, None]


@dataclass
class WithRig(adjust.Packet):
    """Identical noise model and update as adjust.Packet.fit."""
    rig: object = None

    def linearize(self, pose, mix):
        points, jac, dn = pose.differential()
        uv, g = optical(self.rig, pose.cam, points, jac)
        uv, g = self.stroke.project(uv, g)
        e, j = geo.strokes(self.stroke, uv, g)
        r, dr = native(self.rig, pose, self.samples, points, jac, dn)
        floor, fj = geo.ground(self.chart, pose, points, jac, dn, direction=self.level)
        return (np.concatenate([e.ravel(), r, floor]),
                np.vstack([j.reshape(e.size, 9), dr, fj]),
                np.concatenate([np.tile(1. / self.stroke.spread, 2) * mix[0],
                                self.samples.inverse_sigma * mix[1], np.ones(4) * mix[2]]),
                np.concatenate([np.full(e.size, .65), np.full(r.size, .18), np.full(4, 2.)]))


def transfer(start, nominal, trial):
    return geo.Pose(start.center + (trial.center - nominal.center),
                    start.axes @ nominal.axes.T @ trial.axes,
                    start.side * (trial.side / nominal.side), start.cam)


def solve(state, rig):
    evidence = state.evidence
    view = Snapshot.observe(state.chart, evidence.eyes, *evidence.observed, state.proposal)
    anchor, packet = view.pose, view.packet
    trial = WithRig(packet.stroke, packet.samples, packet.chart, packet.level, rig)
    a, _ = packet.fit(anchor)
    b, _ = trial.fit(anchor)
    posed = transfer(anchor, a, b)
    return measure.geometry(posed.side[[1, 2, 0]], posed.points(), posed.cam)
