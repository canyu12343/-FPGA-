"""Robust joint optical/metric adjustment after a physically supported proposal."""
from dataclasses import dataclass
import numpy as np
from .. import measure
from ..panels import need
from ..joint import bundle, lines
from . import projective as geo


@dataclass
class Packet:
    stroke: object
    samples: object
    chart: object
    level: float = .007

    def linearize(self, pose, mix):
        points, grad, dn = pose.differential()
        uv, duv = geo.optical(self.chart.cam, points, grad)
        if hasattr(self.stroke, "project"):
            uv, duv = self.stroke.project(uv, duv)
        e, j = geo.strokes(self.stroke, uv, duv)
        r, g = geo.native(pose, self.samples, points, grad, dn)
        floor, fj = geo.ground(self.chart, pose, points, grad, dn, direction=self.level)
        n = e.size
        errors = np.concatenate((e.ravel(), r, floor))
        jac = np.vstack((j.reshape(n,9),g,fj))
        # Prioritize the two-eye agreement of edge position while retaining an
        # information cap per individual segment and slanted plane.
        weights = np.concatenate((np.tile(1./self.stroke.spread,2)*mix[0],
                                  self.samples.inverse_sigma*mix[1],np.ones(4)*mix[2]))
        soft = np.concatenate((np.full(n,.65),np.full(r.size,.18),np.full(4,2.)))
        return errors, jac, weights, soft

    def fit(self, seed, *, mix=(1.,1.,1.), loops=7):
        pose = seed
        scale = seed.displacement()
        rad = scale/np.linalg.norm(seed.side)
        # All bounds operate on measured pixel scale. No class or known
        # object size enters this stabilization of weakly observed directions.
        prior = np.array([6.,6.,.36, .1,.1,.1, 9.,9.,9.])
        norm = np.array([1.,1.,.1,rad,rad,rad,1.,1.,1.])
        shift = np.zeros(9)
        initial = None
        for _ in range(loops):
            e, jac, w, soft = self.linearize(pose, mix)
            if initial is None:
                initial = e
            robust = w*w/np.sqrt(1.+(e/soft)**2)
            a = (jac.T*robust)@jac+np.diag(prior**-2)
            b = (jac.T*robust)@e + shift/prior**2
            delta = np.linalg.solve(a,-b)
            if np.linalg.norm(delta/norm) < .002:
                break
            pose = pose.step(delta)
            shift += delta
        errors, jac, w, soft = self.linearize(pose, mix)
        inv = np.linalg.inv(a)
        std = np.sqrt(np.maximum(0.,np.diag(inv)))
        n = self.stroke.target.size//2
        def quality(y):
            return [float(np.median(abs(v))) for v in (y[:n],y[n:-4])]
        return pose, dict(lines=len(np.unique(self.stroke.edges,axis=0)), tiles=self.samples.counts,
                          before=quality(initial), after=quality(errors), std=std.tolist(),
                          change=shift.tolist(), prior_rms=float(np.linalg.norm(errors[-4:])))


def run(chart, eyes, q, stable, proposal, *, edges=None, mix=(1.,1.,1.), level=.007, steps=1):
    c = np.array(proposal["corners"], float)
    cam = chart.cam
    seed = pose = geo.Pose.read(c,cam)
    for iteration in range(steps):
        current = pose.points()
        line = (edges or lines.extract)(eyes, current, cam, 5. if not iteration else 3.)
        samples = bundle.quantized_observations(cam, current, q, stable)
        packet = Packet(line, samples, chart, level)
        pose, metrics = packet.fit(pose, mix=mix)
    v = pose.points()
    out = measure.geometry(pose.side[[1,2,0]],v,cam)
    metrics["pixel_shift"] = float(np.linalg.norm(lines.projection(v,cam)-
                                                        lines.projection(c,cam),axis=2).max())
    metrics["ratio"] = (pose.side/seed.side).tolist()
    return out, metrics
