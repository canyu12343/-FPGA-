"""Two-eye contour observations with discrete, competing edge owners.

A printed rule or a shadow can lie parallel to a carton edge. Keep a competing
run instead of averaging the peaks. Fit on interleaved third-of-strip samples,
then compare alternatives on spatially separate held-out samples.
"""
from dataclasses import dataclass
import numpy as np
import cv2
from .kinematic import lines, require


@dataclass(frozen=True)
class Ribbon:
    edge: tuple
    outer: bool
    positions: np.ndarray
    target: np.ndarray
    weight: np.ndarray
    tilt: int
    offset: int
    merit: float


def _sample(img, coords):
    return cv2.remap(img, coords.astype('f').reshape(-1, coords.shape[-2], 2), None,
                     cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).reshape(coords.shape[:-1])


def _extract(eyes, rig, start):
    cam = rig.cam
    vis = lines.visible(start.xyz, cam)
    require(len(vis) >= 4, 'inadequate_faces')
    edges = np.array([x[:2] for x in vis], int)
    verts = start.xyz
    xyz = verts[edges]
    uv = lines.projection(verts, cam)[:, edges]
    delta = uv[:, :, 1]-uv[:, :, 0]
    lengths = np.linalg.norm(delta, axis=2)
    normal = delta[:, :, ::-1]*[-1., 1.]/np.maximum(.01, lengths[..., None])
    # Same fixed fractions in world space; the projections in the two
    # cameras generally do not have equal fractions.
    t = np.linspace(.085, .915, 39)
    c = lines.projection(xyz[:, :1]*(1.-t[:, None])+xyz[:, 1:]*t[:, None], cam)
    r = int(np.clip(np.ceil(np.ptp(uv[0, :, :, 0])*.056), 6, 17))
    steps = np.arange(-r-4, r+5, dtype=float)
    h, w = eyes[0].shape
    coords = c[..., None, :]+normal[:, :, None, None, :]*steps[:, None]
    ok = ((coords[..., 0] >= 1.) & (coords[..., 0] < w-2.) &
          (coords[..., 1] >= 1.) & (coords[..., 1] < h-2.)).all(axis=0)
    values = np.stack([_sample(img, uv1) for img, uv1 in zip(eyes, coords)]).astype(float)
    # Weak derivative smoothing. A wrong border pixel must never generate a run.
    deriv = (values[..., 3:] - values[..., :-3])
    deriv = .5*(deriv[..., :-1]+deriv[..., 1:])
    ok = ok[..., :-4] & ok[..., 4:]
    signed = np.sign(deriv[0])*np.minimum(abs(deriv[0]), abs(deriv[1]))
    signed *= (deriv[0]*deriv[1] > 0.) & ok
    # One response per spatial sample. Saturate contrast so that a single
    # dark printed mark cannot outvote the rest of the edge.
    joint = np.clip(signed/18., -1., 1.)
    u = steps[2:-2]
    sample = np.arange(len(t))
    test = sample % 3 == 1
    for e, (a, b, outer) in enumerate(vis):
        length = float(lengths[:, e].min())
        if length < 11.:
            continue
        # Tilt is in pixels of normal offset at the segment ends. Search
        # multiple line slopes, not just translations of the initial edge.
        tilt = int(np.clip(round(.031*length), 1, 5))
        tg, og = np.meshgrid(np.arange(-tilt, tilt+1), np.arange(-r, r+1), indexing='ij')
        slope, off = tg.ravel(), og.ravel()
        # Interpolate fractional offsets for long, shallow edge runs.
        path = off[:, None]+slope[:, None]*(2.*t-1.)
        idx = np.clip(path-u[0], .0, len(u)-1.00001)
        ix = idx.astype(int)
        f = idx-ix
        est = joint[e, sample, ix]*(1.-f)+joint[e, sample, ix+1]*f
        est[abs(path)>r] = 0.
        score = np.stack((np.maximum(est, 0.), np.maximum(-est, 0.)))[:, :, ~test].mean(2)
        score *= np.exp(-.5*((off/(.8*r))**2 + (slope/(1.6*tilt))**2))
        found = []
        for _ in range(3):
            s, ix = np.unravel_index(np.argmax(score), score.shape)
            fit = float(score[s, ix])
            if fit < .175 or (found and fit < .57*found[0].merit):
                break
            expected = path[ix]
            score[:, abs(off-off[ix]) < 3] = 0.
            # Eye-specific position of this particular transition. Match
            # polarity but do not force identical subpixel locations.
            sign = 1. if s == 0 else -1.
            delta = (u-expected[:, None])
            peak = (sign*signed[e]*(abs(delta) < 1.7)).max(1)
            weights = np.maximum(0., deriv[:, e]*sign)**2
            weights *= np.exp(-.5*(delta/1.95)**2)*(abs(delta) <= 2.5)
            pos = (weights@u)/np.maximum(1.e-8, weights.sum(2))
            valid = ((peak >= 4.) & (abs(pos[0]-pos[1]) < 1.6)
                     & (np.max(abs(pos-expected), axis=0) < 1.45))
            if (np.count_nonzero(valid & ~test) < 10
                    or np.ptp(t[valid & ~test]) < .46):
                continue
            sigma = .52 if outer else .82
            rel = np.clip(peak/18., .12, 1.)*valid
            # Cap the weight of a long stroke; the sampling pitch can be
            # much smaller than the camera's optical blur.
            prec = np.sqrt(np.minimum(14., length/7.)*rel/len(t))/sigma
            target = c[:, e]+pos[:, :, None]*normal[:, e, None]
            found.append(Ribbon((a,b), outer, test, target, prec, int(slope[ix]),
                                int(off[ix]), fit))
            if len(found) == 2:
                break
        if found:
            yield tuple(found)


def observe(eyes, rig):
    runs = tuple(_extract(eyes, rig, rig.start))
    require(len(runs) >= 4 and sum(x[0].outer for x in runs) >= 3,
            'insufficient_contour')
    return runs


@dataclass(frozen=True)
class StrokeSet:
    start: np.ndarray
    end: np.ndarray
    target: np.ndarray
    weight: np.ndarray
    validation: np.ndarray

    @classmethod
    def make(cls, chosen):
        pairs = np.array([r.edge for r in chosen])
        w = np.stack([r.weight for r in chosen])
        y = np.stack([r.target for r in chosen], axis=1)
        pick = w > 0.
        g, t = np.nonzero(pick)
        return cls(pairs[g, 0], pairs[g, 1], y[:, pick], w[pick], chosen[0].positions[t])

    def linear(self, uv, j):
        v = uv[:, self.start]
        direction = uv[:, self.end]-v
        length = np.maximum(.1, np.linalg.norm(direction, axis=-1))
        normal = direction[..., ::-1]*[-1., 1.]/length[..., None]
        diff = v-self.target
        dist = (normal*diff).sum(-1)
        t = -(direction*diff).sum(-1)/length**2
        # Common displacement plus eye difference. Limiting independent
        # disparity evidence prevents counting a shared edge bias twice.
        a = np.einsum('esi,esij->esj', normal, j[:, self.start])
        b = np.einsum('esi,esij->esj', normal, j[:, self.end])
        jac = a+(b-a)*t[..., None]
        return dist, jac


def residual(uv, run):
    a, b = run.edge
    v = uv[:, a]
    d = uv[:, b]-v
    unit = d[:, ::-1]*[-1., 1.]/np.maximum(.1, np.linalg.norm(d, axis=1))[:, None]
    return ((v[:, None]-run.target)*unit[:, None]).sum(2)


def select(runs, uv, test=False):
    """Minimum-cost owner per edge, plus cost on the specified spatial fold."""
    owners, cost = [], 0.
    for choices in runs:
        costs = []
        for run in choices:
            keep = run.positions == test
            mass = run.weight[keep]**2
            if mass.sum() < 1.e-6:
                costs.append(9.)
                continue
            diff = residual(uv, run)[:, keep]
            loss = np.log1p((diff/.8)**2)
            costs.append(float(np.average(loss.mean(0), weights=mass)-.65*np.log(run.merit)))
        idx = int(np.argmin(costs))
        owners.append(idx)
        cost += costs[idx]
    return tuple(owners), cost/len(owners)
