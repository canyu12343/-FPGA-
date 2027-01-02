"""Separate silhouette angles from measured inverse-depth scale.

Use millimetres in the scene and pixel-like quantities in the solver. No
external reference image, physical size, selected target or training data.
"""
from dataclasses import dataclass
import cv2
import numpy as np

from ...joint import lines
from ...panels import need
from ..support_fit.kinematic import Pose, COEF


@dataclass(frozen=True)
class Lean:
    cam: dict
    seed: Pose
    normal: np.ndarray
    height: float
    sigma: float
    orientation_step: float

    @classmethod
    def make(cls, cam, pose, normal, height, sigma):
        n = np.asarray(normal, float)
        need(n.shape == (3,) and abs(n@n-1.) < 1e-5 and n@pose.axes[0] > .98
             and cam['fx'] > 0. and cam['fy'] > 0. and cam['baseline_mm'] > 0.
             and height > 0. and sigma >= 0., 'invalid_optics')
        return cls(cam, pose, n, height, max(.045, sigma),
                   pose.center[2]/(cam['fx']*np.linalg.norm(pose.spans)))

    def vector(self, pose):
        f = float(self.cam['fx'])
        b = float(self.cam['baseline_mm'])
        k = f / pose.center[2]
        orient = np.arctan2(np.cross(self.seed.axes[0], self.seed.axes[1]) @ pose.axes[1],
                            self.seed.axes[1] @ pose.axes[1])
        return np.r_[(pose.center[:2]-[b/2., 0.])*k, pose.spans*k, b*k,
                     orient/self.orientation_step]

    def axes(self, x):
        u, v = self.seed.axes[0], self.seed.axes[1:]
        a = self.orientation_step*x[6]
        return np.vstack((u, v*np.cos(a)+np.cross(u, v)*np.sin(a)))

    def center(self, x):
        return np.array([x[0]+.5*x[5], x[1], self.cam['fx']])

    def model(self, x):
        need(np.isfinite(x).all() and x[2:6].min() > 0., 'negative_prism')
        k = self.cam['baseline_mm']/x[5]
        return Pose(k*self.center(x), self.axes(x), k*x[2:5])

    def projection(self, x):
        z = self.center(x) + COEF @ (self.axes(x)*x[2:5, None])
        u = z[:, 0] - np.array([[0.], [x[5]]])
        f = self.cam['fx']
        pix = u*f/z[:, 2] + self.cam['cx'] - np.array([[0.], [self.cam['d_cx']]])
        row = z[:, 1]*self.cam['fy']/z[:, 2] + self.cam['cy']
        return np.stack([pix, np.broadcast_to(row, pix.shape)], axis=2)

    def contact(self, x):
        foot = self.center(x) - .5*x[2]*self.seed.axes[0]
        return foot@self.normal+self.height*x[5]/self.cam['baseline_mm']


@dataclass(frozen=True)
class Faces:
    rays: np.ndarray
    index: np.ndarray
    code: np.ndarray
    weight: np.ndarray
    side: np.ndarray

    @classmethod
    def read(cls, rig, x, q, valid):
        cam = rig.cam
        points = rig.model(x).xyz
        facing = lines.facing(points, cam)
        image = rig.projection(x)[0]
        h, w = q.shape
        records = []
        bit = lines.COEFFICIENTS
        for pole, k in zip(*np.nonzero(facing)):
            polygon = image[bit[:, k]==pole]
            lo = np.maximum(0, np.floor(polygon.min(0)).astype(int)-2)
            hi = np.minimum([w, h], np.ceil(polygon.max(0)).astype(int)+3)
            if min(hi-lo) < 10:
                continue
            mask = np.zeros(tuple((hi-lo)[::-1]), 'u1')
            hull = cv2.convexHull(np.rint(polygon-lo).astype('i4'))
            cv2.fillConvexPoly(mask, hull, 1)
            tile = np.s_[lo[1]:hi[1], lo[0]:hi[0]]
            width = max(2, min(6, int(min(hi-lo)*.09)))
            inset = cv2.erode(mask, np.ones((2*width+1,)*2, 'u1'))
            v, u = np.nonzero(valid[tile] & inset.astype(bool) & (q[tile] > 0) & (q[tile] < 6144))
            if len(u) < 16:
                continue
            v, u = v + lo[1], u + lo[0]
            if len(u) > 360:
                take = np.linspace(0, len(u)-1, 360).astype(int)
                v, u = v[take], u[take]
            n = len(u)
            records.append(np.column_stack([(u-cam['cx'])/cam['fx'], (v-cam['cy'])/cam['fy'],
                np.ones(n), np.full(n,k), q[v, u].astype(float)/64. - cam['d_cx'],
                np.full(n, np.sqrt(min(1.,n/90.)/n)), np.full(n,pole-.5)]))
        need(records, 'no_native_patch')
        raw = np.concatenate(records)
        return cls(raw[:, :3], raw[:, 3].astype(int), *raw[:, 4:].T)

    def residual(self, rig, x):
        axes = rig.axes(x)
        # Signed plane n dot X = offset. Cameras share the rectified Z axis.
        offset = (axes@rig.center(x))[self.index] + self.side*x[2+self.index]
        need(np.min(abs(offset)) > 1.e-4, 'grazing_projection')
        expected = rig.cam['fx']*x[5]*np.sum(self.rays*axes[self.index],1)/offset
        return expected-self.code


def solve(rig, start, trace, faces):
    """A robust fit with one vote per visible face and one per observed eye line."""
    x = start.copy()
    line_weight = trace.weight*np.where(trace.outer, 1., .85)
    w = np.r_[line_weight, 3.*faces.weight, 1.]**2
    def residual(p):
        edge = trace.distance(rig.projection(p))
        depth = faces.residual(rig, p)
        return np.r_[edge/.45, depth/rig.sigma, rig.contact(p)/.7]
    def score(e):
        return float(w@np.log1p((e/2.)**2))
    # Parameterization is approximately isotropic in screen pixels, except
    # inverse depth. A tighter step there avoids numerical drift at distance.
    steps = np.diag([.006]*5+[.0005, .006])
    r = residual(x)
    start_score = score(r)
    damping = 2.e-3
    for _ in range(16):
        jac = np.column_stack([(residual(x+s)-r)/s[i] for i,s in enumerate(steps)])
        g = jac.T*(w/(4.+r*r))
        h = g@jac
        prior = np.diag(np.maximum(np.diag(h), 1.e-7))
        dx = np.linalg.solve(h+prior*damping, -g@r)
        if np.linalg.norm(dx) < 1.e-4:
            break
        y = x+dx
        if y[2:6].min() > 0. and abs(y[6]*rig.orientation_step) < .45:
            candidate = residual(y)
            if score(candidate) < score(r):
                x, r = y, candidate
                damping = max(1.e-7, damping*.25)
                continue
        damping *= 10.
    p = rig.projection(x)
    need(np.isfinite(p).all(), 'invalid_projection')
    delta = np.linalg.norm(p-rig.projection(start), axis=2).max()
    edge = np.abs(trace.distance(p))
    q = np.abs(faces.residual(rig, x))
    out = dict(prior=start_score, cost=score(r), move=float(delta), seat=float(rig.contact(x)),
               edge75=float(np.percentile(edge,75)), depth75=float(np.percentile(q,75)),
               plane_count=len(np.unique(faces.index)))
    return x,out
