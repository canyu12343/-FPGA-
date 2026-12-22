"""Binocular line evidence for a rigid cuboid. No reference image required."""
from dataclasses import dataclass
import cv2
import numpy as np
from .. import panels, measure
from ..panels import need

BITS = np.array([1, 2, 4])
COEFFICIENTS = ((np.arange(8)[:, None] & BITS) != 0).astype(float)
TRANSITIONS = np.array(measure.EDGES)
EPS = 1.e-9


def basis(vertices):
    axes = vertices[BITS]-vertices[0]
    dims = np.linalg.norm(axes, axis=1)
    need(dims.min() > 0., "empty_volume")
    return axes/dims[:, None], dims


def facing(vertices, cam):
    """A face must face both optical centres to contribute image evidence."""
    axes, sizes = basis(vertices)
    observers = np.array([[0., 0., 0.], [cam["baseline_mm"], 0., 0.]])
    side = (observers-vertices[0])@axes.T
    return np.stack([side.max(0) < 0., side.min(0) > sizes], axis=0)


def visible(vertices, cam):
    faces = facing(vertices, cam)
    output = []
    for i, j in TRANSITIONS:
        count = sum(faces[int(bool(k & i)), n] for n, k in enumerate(BITS) if (i ^ j) != k)
        if count:
            output.append((int(i), int(j), count == 1))
    return output


def projection(vertices, cam):
    return np.array([panels.project(vertices, cam, eye) for eye in range(2)])


def sample(img, xy):
    size = xy.shape
    return cv2.remap(img, xy.astype("f").reshape(-1, size[-2], 2), None,
                     cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).reshape(size[:-1]).astype(float)


@dataclass(frozen=True)
class Lines:
    edges: np.ndarray
    target: np.ndarray
    spread: np.ndarray
    strength: np.ndarray
    outer: np.ndarray
    paired: np.ndarray

    def distance(self, projection):
        start = projection[:, self.edges[:, 0]]
        diff = projection[:, self.edges[:, 1]]-start
        err = self.target-start
        return (diff[..., 0]*err[..., 1]-diff[..., 1]*err[..., 0])/np.maximum(
            EPS, np.hypot(diff[..., 0], diff[..., 1]))


def extract(eyes, vertices, cam, radius=4.):
    """Measure oriented step transitions in two eyes, not synthetic depth.

    Probe along the current projected segment normals, select a signed
    edge run shared by both cameras, then localize each eye independently.
    Close, unresolved parallel outlines receive no duplicated weight.
    """
    pairs = np.asarray(visible(vertices, cam), int)
    uv = projection(vertices, cam)
    edges = pairs[:, :2]
    corners = uv[:, edges]
    vec = corners[:, :, 1]-corners[:, :, 0]
    length = np.linalg.norm(vec, axis=-1)
    normal = vec[..., [1, 0]]*[-1., 1.]/np.maximum(1., length[:, :, None])
    step = .5
    offsets = np.arange(-radius-2., radius+2.+1.e-5, step)
    positions = np.linspace(.075, .925, 35)
    # Fractions are specified on the same 3D segment. Fractions on the
    # two image projections differ when the segment recedes in depth.
    world = vertices[edges[:, 0], None]*(1.-positions[:, None])+vertices[edges[:, 1], None]*positions[:, None]
    centers = projection(world, cam)
    coords = centers[:, :, :, None, :]+normal[:, :, None, None, :]*offsets[:, None]
    h, w = eyes[0].shape
    inside = np.all((coords > 1.) & (coords < [w-2., h-2.]), axis=(0, 3, 4))
    signal = np.array([sample(im, xy) for im, xy in zip(eyes, coords, strict=True)])
    # A centred derivative of a mildly smoothed optical step.
    deriv = signal[..., 4:]-signal[..., :-4]
    domain = offsets[2:-2]
    sign = np.sign(deriv[0])
    joint = np.minimum(abs(deriv[0]), abs(deriv[1]))*sign*(deriv[0]*deriv[1] > 0.)
    valid = (length.min(0) > 8.)[:, None] & inside
    # Suppress evidence close to another nearly parallel projected segment.
    # For a thin lid, resolving just one line is not evidence of both edges.
    for s in range(len(edges)):
        same = np.abs(normal[0]@normal[0, s]) > .95
        same[s] = False
        for k in np.flatnonzero(same):
            dv = centers[:, s]-corners[:, k, :1]
            gap = abs((dv*normal[:, k, None]).sum(-1))
            a = (dv*vec[:, k, None]).sum(-1)/np.maximum(1., length[:, k, None]**2)
            valid[s] &= ~((gap < 3.25) & (a >= -.01) & (a <= 1.01)).any(0)
    contrast = np.clip(joint/20., -1., 1.)*valid[:, :, None]
    scores = np.stack([np.maximum(0., contrast).mean(1), np.maximum(0., -contrast).mean(1)], axis=1)
    scores *= np.exp(-.5*(domain[None, None]/(radius*.75))**2)
    indices = scores.reshape(len(edges), -1).argmax(1)
    first = domain[indices % len(domain)]
    polarity = np.where(indices < len(domain), 1., -1.)
    mask = abs(domain-first[:, None]) <= 1.75
    peak = np.max(joint*polarity[:, None, None]*mask[:, None], axis=-1)
    keep = valid & (peak > 5.)
    weights = np.maximum(deriv*polarity[None, :, None, None], 0.)**2
    weights *= (abs(domain-first[:, None]) <= 2.)[None, :, None]
    offset = (weights@domain)/np.maximum(EPS, weights.sum(-1))
    keep &= abs(offset[0]-offset[1]) < 1.25
    midpoint = offset.mean(0)
    keep &= abs(midpoint-first[:, None]) <= 1.45
    # Differential contrast at a corner is an uncertain landmark. Adjacent
    # samples from one physical edge must not act as unlimited independent votes.
    soft = np.minimum(1., peak/20.)*keep
    strength = soft.mean(1)
    paired = keep.mean(1)
    enabled = (paired >= .37) & (strength > .18)
    need(np.count_nonzero(enabled) >= 3, "too_few_optical_lines")
    a, b = np.nonzero(keep & enabled[:, None])
    target = centers[:, a, b]+normal[:, a]*offset[:, a, b, None]
    effective = np.clip(length.min(0)/8., 1., 14.)
    outer = pairs[:, 2].astype(bool)
    sigma = np.where(outer, .60, .85)
    spread = sigma[a]*np.sqrt(positions.size/(effective[a]*np.maximum(.1, soft[a, b])))
    return Lines(edges[a], target, spread, strength, outer, paired)
