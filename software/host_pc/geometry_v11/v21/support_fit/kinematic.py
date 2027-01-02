"""Cuboid in rectified left coordinates, with an explicit binocular scale mode.

The camera rig midpoint is used for a common dilation. Image-plane shifts,
scale, rotation, and three independent spans are relinearised at every step.
Axis 0 is upright; axes 1 and 2 retain their correspondence, even at a square.
"""
from dataclasses import dataclass
import cv2
import numpy as np

from ... import measure, panels
from ...joint import lines

require = panels.need
COEF = lines.COEFFICIENTS - .5


def cross_matrix(t):
    a, b, c = np.moveaxis(t, -1, 0)
    z = np.zeros_like(a)
    return np.stack((z, -c, b, c, z, -a, -b, a, z), axis=-1).reshape(a.shape + (3, 3))


@dataclass(frozen=True)
class Pose:
    center: np.ndarray
    axes: np.ndarray
    spans: np.ndarray

    @classmethod
    def from_vertices(cls, corners):
        xyz = np.asarray(corners, float)
        require(xyz.shape == (8, 3) and np.isfinite(xyz).all() and
                xyz[:, 2].min() > 0., 'invalid_seed')
        axes, sizes = lines.basis(xyz)
        require(np.max(abs(axes@axes.T - np.eye(3))) < 1.e-5 and
                np.max(abs(xyz-xyz.mean(0)-COEF@(axes*sizes[:, None]))) < .01,
                'nonrigid_seed')
        return cls(xyz.mean(0), axes, sizes)

    @property
    def xyz(self):
        return self.center + COEF @ (self.axes * self.spans[:, None])

    def model(self, cam):
        return measure.geometry(self.spans[[1, 2, 0]], self.xyz, cam)


class Rig:
    def __init__(self, base, cam, normal, height):
        self.start = base
        self.cam = cam
        self.mid = np.array([cam['baseline_mm']*.5, 0., 0.])
        self.n = np.asarray(normal, float)
        self.h = float(height)
        self.f = float(cam['fx'])
        self.fb = self.f * cam['baseline_mm']
        require(self.n.shape == (3,) and abs(np.linalg.norm(self.n)-1.) < 1.e-5
                and self.h > 0. and self.fb > 0. and cam['fy'] > 0., 'invalid_rig')
        require(self.n @ base.axes[0] > .96, 'upright_mismatch')
        self.mm = base.center[2] / self.f
        self.scale = base.center[2] / self.fb
        self.rad = 2.*self.mm / np.linalg.norm(base.spans)

    def linear(self, p):
        dc, du, ds = np.zeros((3, 9)), np.zeros((3, 3, 9)), np.zeros((3, 9))
        dc[0, 0] = dc[1, 1] = self.mm
        dc[:, 2] = (p.center - self.mid) * self.scale
        ds[:, 2] = p.spans * self.scale
        ds[:, 6:9] = np.eye(3) * self.mm
        du[:, :, 3:6] = -cross_matrix(p.axes) * self.rad
        dv = p.axes[:, :, None]*ds[:, None, :] + du*p.spans[:, None, None]
        return dc, du, ds, dc[None] + (COEF @ dv.reshape(3, 27)).reshape(8, 3, 9)

    def move(self, p, dx):
        factor = 1. + self.scale*dx[2]
        c = self.mid + factor*(p.center - self.mid)
        c[:2] += self.mm*dx[:2]
        sizes = p.spans*factor + dx[6:]*self.mm
        r = cv2.Rodrigues(self.rad*dx[3:6])[0]
        return Pose(c, p.axes@r.T, sizes)

    def project(self, p, dv):
        uv = lines.projection(p.xyz, self.cam)
        cx = np.array([self.cam['cx'], self.cam['cy']])[None, None, :] + np.array(
            [[0., 0.], [-self.cam['d_cx'], 0.]])[:, None, :]
        j = dv[None, :, :2, :]*np.array([self.f, self.cam['fy']])[None, None, :, None]
        j = (j - (uv-cx)[..., None]*dv[None, :, 2:3, :])/p.xyz[None, :, 2:3, None]
        return uv, j

    def plausible(self, p):
        return (np.all(np.isfinite(p.spans)) and np.min(p.spans/self.start.spans) > .70
                and np.max(p.spans/self.start.spans) < 1.33 and
                .88 < p.center[2]/self.start.center[2] < 1.12 and
                np.min((p.axes*self.start.axes).sum(1)) > .977 and np.min(p.xyz[:, 2])>1.)

    def priors(self, p, jac, contact):
        dc, du, ds, _ = jac
        # Scale-independent shape and bearing prior. One floor observation, not
        # four copies of a centre-height residual treated as independent data.
        base = self.start
        k = p.center[2]/base.center[2]
        dk = dc[2]/base.center[2]
        center0 = base.center-self.mid
        shift = p.center-self.mid-center0*k
        span = p.spans-base.spans*k
        ground = float(self.n @ p.center+self.h-.5*p.spans[0])
        nd = self.n@dc - .5*ds[0]
        sig_ground = max(2., .006*base.center[2])
        if contact:
            sig_ground *= .32
        weight = np.array([4.*self.mm]*2+[.32*self.scale]+[.015]*3+
                          [sig_ground]+[max(5.*self.mm, .055*d) for d in base.spans]+[.10]*3)
        err = np.concatenate((shift[:2], [k-1.], p.axes[0]-self.n, [ground], span,
                              p.axes[1]-base.axes[1]))
        j = np.vstack((dc[:2]-center0[:2, None]*dk, dk, du[0], nd,
                       ds-base.spans[:, None]*dk, du[1]))
        return err/weight, j/weight[:, None]
