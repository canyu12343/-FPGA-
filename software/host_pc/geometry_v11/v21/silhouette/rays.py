"""Variable projection for an upright box under calibrated binocular projection.

For a fixed yaw and upright, a measured image line and a plane disparity
are both affine constraints in the same six unknowns. No hidden face
measurements, inferred 3-D points, known side lengths or trained weights.
"""
from dataclasses import dataclass
import numpy as np

from ...joint import lines
from ...panels import need
from ..support_fit.kinematic import Pose, COEF


@dataclass(frozen=True)
class Camera:
    cam: dict
    base: Pose

    def __post_init__(self):
        need(self.cam['fx'] > 0. and self.cam['fy'] > 0. and self.cam['baseline_mm'] > 0.
             and self.base.xyz[:, 2].min() > 0., 'invalid_camera')

    def encode(self, pose):
        """Transverse midpoint coordinates, spans, effective disparity. Pixel units."""
        m = pose.center.copy()
        m[0] -= .5*self.cam['baseline_mm']
        return np.r_[m[:2], pose.spans, self.cam['baseline_mm']] * (self.cam['fx']/m[2])

    def orientation(self, yaw):
        # Rodrigues restricted to box up, preserving the discrete vertex order.
        ax = self.base.axes
        d = ax[1:] * np.cos(yaw) + np.cross(ax[0], ax[1:]) * np.sin(yaw)
        return np.vstack((ax[0], d))

    def decode(self, p, yaw):
        need(np.isfinite(p).all() and np.min(p[2:]) > 0., 'negative_size')
        scale = self.cam['baseline_mm']/p[5]
        m = np.array([p[0]+p[5]/2., p[1], self.cam['fx']])*scale
        return Pose(m, self.orientation(yaw), p[2:5]*scale)

    def line_rows(self, observations, axes):
        """Rows on endpoint rays of observed 2-D lines, divided by seed Z."""
        o = observations
        f = self.cam['fx']
        r = np.empty((len(o.index), 3))
        r[:, 0] = o.normal[:, 0]
        r[:, 1] = o.normal[:, 1] * self.cam['fy']/f
        d = np.array([self.cam['cx'], self.cam['cy']]) - o.point
        d[:, 0] -= o.eye * self.cam['d_cx']
        r[:, 2] = (d * o.normal).sum(1)/f
        a = np.empty((len(r), 6))
        a[:, :2] = r[:, :2]
        a[:, 2:5] = (r @ axes.T) * COEF[o.index]
        a[:, 5] = (.5 - o.eye) * r[:, 0]
        z = self.base.xyz[o.index, 2]/self.base.center[2]
        return a/z[:, None], -f*r[:, 2]/z

    def depth_rows(self, samples, axes):
        """Pixel disparity is affine in ray direction on one visible plane.

        Scale by the nominal plane distance. The disparity term carries the
        -B/2 offset of the left camera relative to the rig midpoint.
        """
        k = samples.ray[:, 3].astype(int)
        index = samples.index[k]
        n = axes[k]
        f = self.cam['fx']
        d = samples.code
        nominal = self.base
        plane = ((nominal.xyz[samples.index]*nominal.axes).sum(1)
                 * f/nominal.center[2])[k]
        need(np.min(abs(plane)) > 1.e-6, 'grazing_face')
        a = np.zeros((len(d), 6))
        a[:, :2] = n[:, :2] * d[:, None]
        a[np.arange(len(d)), 2+k] = COEF[index, k]*d
        a[:, 5] = .5*d*n[:, 0] - f*(n*samples.ray[:, :3]).sum(1)
        return a / plane[:, None], -f*n[:, 2]*d / plane
