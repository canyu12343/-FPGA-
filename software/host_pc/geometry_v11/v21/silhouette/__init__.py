"""Binocular supporting-line fit. The caller retains all original vetoes."""
from dataclasses import dataclass

import numpy as np

from ...joint import bundle, lines
from ...panels import need
from ..support_fit.kinematic import Pose
from .rays import Camera
from . import segments


@dataclass(frozen=True)
class System:
    camera: Camera
    edges: segments.Observations
    depth: object

    @classmethod
    def prepare(cls, seed, cam, eyes, q, stable):
        base = Pose.from_vertices(seed['corners'])
        edges = segments.observe(base, cam, eyes)
        depth = bundle.quantized_observations(cam, base.xyz, q, stable)
        need(sum(n > 0 for n in depth.counts) >= 2, 'one_range_only')
        return cls(Camera(cam, base), edges, depth)

    def solve(self, yaw):
        camera, edge, tiles = self.camera, self.edges, self.depth
        axes = camera.orientation(yaw)
        p = camera.encode(camera.base)
        le, re = camera.line_rows(edge, axes)
        ld, rd = camera.depth_rows(tiles, axes)
        # Balance the two endpoints by the observed line length and support.
        # The native tile cap already accounts for correlated disparity.
        ew = edge.weight/.45
        dw = tiles.inverse_sigma
        prior = 1./np.array([3., 3., 5., 5., 5., .50])
        a = np.vstack((le*ew[:, None], ld*dw[:, None], np.diag(prior)))
        b = np.concatenate((re*ew, rd*dw, p*prior))
        x = p
        end = len(re) + len(rd)
        for _ in range(6):
            r = a@x-b
            w = np.ones_like(r)
            w[:end] /= 1.+(r[:end]/2.)**2
            normal = a.T*w
            x = np.linalg.solve(normal@a, normal@b)
        r = a@x-b
        obj = 4.*np.log1p((r[:end]/2.)**2).sum() + r[end:]@r[end:]
        obj += (yaw/np.deg2rad(2.))**2
        return float(obj), x

    def propose(self):
        best = 0.
        score, p = self.solve(best)
        locked = self.camera.decode(p, 0.)
        for step in (1.5, .5, 1./6., 1./18.):
            center = best
            for direction in (-2, -1, 1, 2):
                theta = center+direction*np.deg2rad(step)
                trial, x = self.solve(theta)
                if trial < score:
                    p, score, best = x, trial, theta
        return (locked, self.camera.decode(p, best)), dict(yaw_deg=float(np.rad2deg(best)),
                lines=len(self.edges.index)//2, faces=self.depth.counts, objective=score)


def compare(base, state, cam):
    ev = state.evidence
    system = System.prepare(base, cam, ev.eyes, *ev.observed)
    (locked, posed), stats = system.propose()
    return dict(locked=locked, yaw=posed), stats
