"""Offline multi-hypothesis binocular fit. No labels, object identity or persistence."""
from dataclasses import dataclass
import numpy as np
from .kinematic import Pose, Rig, lines, require
from .depth import Depth
from . import ribbons


@dataclass(frozen=True)
class Solution:
    pose: Pose
    cost: float
    test: float
    owners: tuple
    contact: bool


def _raw(j, r, s, mass, robust):
    norm = r/s
    # Smooth L1. Use the same objective for the damped update and comparisons.
    h = np.hypot(1., norm/robust)
    scale = np.sqrt(mass/h)/s
    return j*scale[:, None], r*scale, float(np.dot(mass, 2.*robust**2*(h-1.)))


@dataclass
class Problem:
    rig: Rig
    runs: tuple
    depth: Depth

    @classmethod
    def create(cls, model, cam, n, h, eyes, q, valid):
        require(len(eyes)==2 and all(i.ndim == 2 and i.shape==q.shape and
                i.dtype == np.uint8 for i in eyes), 'mismatched_views')
        rig = Rig(Pose.from_vertices(model['corners']), cam, n, h)
        return cls(rig, ribbons.observe(eyes, rig), Depth.observe(rig, q, valid))

    def _loss(self, p, strips, contact, *, all_pixels=False):
        d, rig = self.depth, self.rig
        deriv = rig.linear(p)
        uv, duv = rig.project(p, deriv[-1])
        pe, pj = rig.priors(p, deriv, contact)
        er, ej = strips.linear(uv, duv)
        dr, dj = d.linear(rig, p, deriv)
        u = slice(None) if all_pixels else ~strips.validation
        v = slice(None) if all_pixels else ~d.validation
        weight = np.tile(strips.weight[u]**2, 2)
        branches = [_raw(ej[:, u].reshape(-1, 9), er[:, u].ravel(), .68, weight*.46, 1.2),
                    _raw(dj[v], dr[v], d.sigma[v], d.mass[v], 1.35),
                    _raw(pj, pe, 1., np.ones(len(pe)), 1.8)]
        jac = np.vstack([b[0] for b in branches])
        residual = np.concatenate([b[1] for b in branches])
        return (jac.T@jac, jac.T@residual, sum(b[2] for b in branches))

    def _test(self, p):
        rig, d = self.rig, self.depth
        uv = lines.projection(p.xyz, rig.cam)
        _, ec = ribbons.select(self.runs, uv, test=True)
        deriv = rig.linear(p)
        dr, _ = d.linear(rig, p, deriv)
        valid = d.validation
        dc = np.average(np.log1p((dr[valid]/d.sigma[valid])**2), weights=d.mass[valid])
        pe, _ = rig.priors(p, deriv, False)
        return float(ec+.64*dc+.04*np.log1p(pe**2).sum())

    def solve(self, owners, contact=False, *, start=None, all_pixels=False, steps=7):
        rig = self.rig
        p = rig.start if start is None else start
        chosen = [r[o] for r,o in zip(self.runs,owners,strict=True)]
        strokes = ribbons.StrokeSet.make(chosen)
        h, g, cost = self._loss(p, strokes, contact, all_pixels=all_pixels)
        damping = .001
        for _ in range(steps):
            dx = np.linalg.solve(h+np.diag((np.diag(h)+.01)*damping),-g)
            if np.linalg.norm(dx)<.001:
                break
            q = rig.move(p, dx)
            if rig.plausible(q):
                cand = self._loss(q, strokes, contact, all_pixels=all_pixels)
                if cand[-1] <= cost:
                    p, (h, g, cost) = q, cand
                    damping = max(.00005, damping*.25)
                    continue
            damping = min(1.e3, damping*15.)
        return Solution(p,cost,self._test(p),tuple(owners),contact)

    def candidates(self):
        # Compare the dominant boundary with floor and shadow alternatives.
        root = (0,)*len(self.runs)
        options = [self.solve(root), self.solve(root, True)]
        # An alternate needs a separate, well-supported physical line.
        competing = [(s[1].merit/s[0].merit, i) for i,s in enumerate(self.runs) if len(s)>1]
        for _, k in sorted(competing, reverse=True)[:3]:
            flip = tuple(int(i==k) for i in range(len(root)))
            options.append(self.solve(flip))
        return options

    def compare(self):
        # Select with the other spatial fold and independent depth tiles.
        opts = self.candidates()
        first, seated = opts[:2]
        best = min(opts, key=lambda s:s.test)
        start_test = self._test(self.rig.start)
        # A winner is fixed before adding the held-out points. Do not let a
        # displayed result degrade when the challenger lacks independent gain.
        winner = self.solve(best.owners, best.contact, start=best.pose, all_pixels=True, steps=4)
        accepted = (winner.test <= start_test and best.test < start_test)
        return {'direct':first.pose, 'seat':seated.pose, 'auction':winner.pose,
                'guarded':winner.pose if accepted else self.rig.start}, dict(
            contenders=len(opts), changed_owner=bool(any(best.owners)), seated=bool(best.contact),
            anchors=len(self.runs), cells=len(self.depth.code), accepted=bool(accepted),
            start=start_test, final=winner.test, reserve=best.test)
