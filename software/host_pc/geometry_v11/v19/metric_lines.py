"""Binocular finite edges on the rectified integer pixel lattice.

Line observations are measured from luminance. They contain no disparity or
range. The two views share a polarity and an edge identity, never a position.
Do not count a single intensity transition twice when the lid is unresolved.
"""
from dataclasses import dataclass

import numpy as np

from ..joint import lines
from ..panels import need


@dataclass(frozen=True)
class Stroke:
    ends: tuple
    target: np.ndarray
    valid: np.ndarray
    sigma: float
    length: float
    slope: np.ndarray
    residual: np.ndarray
    normals: np.ndarray


def _track(image, points, axis, other, along, cross):
    """Take true integer scan lines. Do not sample a resampled strip twice."""
    anchor = points[..., 0, :]
    tangent = points[..., 1, :]-anchor
    a = anchor[np.arange(len(axis)), axis, None]
    du = tangent[np.arange(len(axis)), axis, None]
    u = np.rint(a+du*along).astype(int)
    t = (u-a)/np.where(abs(du) > 1.e-6, du, 1.)
    mid = (anchor[np.arange(len(axis)), other, None] +
           tangent[np.arange(len(axis)), other, None]*t)
    v = np.rint(mid).astype(int)[..., None]+cross
    x = np.where(axis[:, None, None] == 0, u[..., None], v)
    y = np.where(axis[:, None, None] == 0, v, u[..., None])
    h, w = image.shape
    safe = np.all((x >= 1) & (y >= 1) & (x < w-1) & (y < h-1), axis=-1)
    data = image[y.clip(0, h-1), x.clip(0, w-1)].astype(float)
    return u, mid, v, t, safe, data


def locate(eyes, pose):
    """Return line fits and inlier pixels shared across calibrated eyes."""
    points, cam = pose.points(), pose.cam
    pairs = np.asarray(lines.visible(points, cam), int)
    need(len(pairs) >= 3, "too_few_visible_edges")
    sections = lines.projection(points, cam)[:, pairs[:, :2]]
    vector = sections[:, :, 1]-sections[:, :, 0]
    length = np.linalg.norm(vector, axis=-1)
    axis = abs(vector).min(0).argmax(1)
    other = 1-axis
    index = np.arange(len(pairs))
    # Work in 3D fractions. Fractions on the two projections differ in general.
    f = np.linspace(.08, .92, 41)
    z0, z1 = points[pairs[:, 0], 2], points[pairs[:, 1], 2]
    along = f*z1[:, None]/(z0[:, None]*(1.-f)+z1[:, None]*f)
    cross = np.arange(-6, 7)
    scans = [_track(im, q, axis, other, along, cross) for im, q in zip(eyes, sections, strict=True)]
    u, mid, v, t, safe, data = [np.stack(a) for a in zip(*scans, strict=True)]
    usable = safe.all(0) & (length.min(0)[:, None] >= 12.)
    # A pair of almost coincident, parallel projected edges is one band.
    normal = vector[..., [1, 0]]*[-1., 1.]/np.maximum(.1, length[..., None])
    centers = sections[:, :, :1, :]+vector[:, :, None]*t[..., None]
    for j in index:
        near = np.flatnonzero((abs(normal[0]@normal[0, j]) > .95) & (index != j))
        if not len(near):
            continue
        delta = centers[:, j:j+1]-sections[:, near, :1]
        dist = abs(np.sum(delta*normal[:, near, None], axis=-1))
        s = np.sum(delta*vector[:, near, None], axis=-1)/np.maximum(.1, length[:, near, None]**2)
        usable[j] &= ~np.any((dist < 4.) & (s >= -.01) & (s <= 1.01), axis=(0, 1))
    # Find the polarity of the *run*, then fit each gradient centre. A paired
    # mark in the interior cannot vote more strongly than a long, faint seam.
    offsets = v[..., 1:-1] - mid[..., None]
    gradient = data[..., 2:] - data[..., :-2]
    nearest = np.exp(-.5*(offsets/1.8)**2)
    vote = np.sum(np.clip(gradient/24., -1., 1.)*nearest, axis=-1)
    joint = np.where(vote[0]*vote[1] > 0., np.sign(vote[0])*np.minimum(abs(vote[0]), abs(vote[1])), 0.)
    polarity = np.sign((joint*usable).sum(1))
    strength = gradient*polarity[None, :, None, None]
    peak = (np.maximum(0., strength)*nearest).argmax(axis=-1)
    center = np.take_along_axis(offsets, peak[..., None], axis=-1)[..., 0]
    mass = np.maximum(0., np.diff(data)*polarity[None, :, None, None])
    loc = v[..., :-1]+.5-mid[..., None]
    # Symmetric finite support centred on the previous intensity derivative
    # centre. Integrating first differences over fractional endpoints avoids
    # a lattice jump when the strongest derivative switches pixels.
    for _ in range(3):
        w = mass*np.clip(3.-abs(loc-center[..., None]), 0., 1.)
        center = np.sum(w*loc, axis=-1)/np.maximum(.1, w.sum(-1))
    selected = np.take_along_axis(strength, peak[..., None], axis=-1)[..., 0]
    usable &= ((selected.min(0) >= 5.) & (abs(center[0]-center[1]) < 1.25) &
               (abs(center).max(0) <= 3.5))
    output = []
    for j in index:
        enabled = usable[j]
        if enabled.sum() < 14 or np.ptp(f[enabled]) < .52:
            continue
        offset = center[:, j]
        base = np.stack([np.ones_like(t[:, j]), t[:, j]-.5], -1)
        good = np.minimum(1., selected[:, j]/20.)*enabled[None]
        result = np.column_stack([np.median(offset[:, enabled], axis=1), np.zeros(2)])
        for _ in range(4):
            err = offset - (base@result[..., None])[..., 0]
            weights = good/np.hypot(1., err/.35)
            product = base.swapaxes(1, 2)*weights[:, None]
            gram = product@base
            result = np.linalg.solve(gram, product@offset[..., None])[..., 0]
        err = offset - (base@result[..., None])[..., 0]
        spread = 1.4826*np.median(abs(err[:, enabled]), 1)
        valid = enabled & (abs(err).max(0) < 1.25)
        if valid.sum() < 14 or np.ptp(f[valid]) < .52 or spread.max() > .85:
            continue
        # Repeated scans of the same native row do not create extra samples.
        target = np.empty((2, len(f), 2))
        target[:, :, axis[j]] = u[:, j]
        target[:, :, other[j]] = mid[:, j]+offset
        segment = sections[:, j].copy()
        segment[:, :, other[j]] += result[:, :1]+result[:, 1:]*np.array([-.5, .5])
        line = np.cross(np.c_[segment[:, 0], np.ones(2)],
                        np.c_[segment[:, 1], np.ones(2)])
        line /= np.linalg.norm(line[:, :2], axis=1)[:, None]
        noise = np.hypot(.25 if pairs[j, 2] else .35, spread.max())
        output.append(Stroke(tuple(map(int, pairs[j, :2])), target, valid, float(noise),
                             float(length[:, j].min()), result, spread, line))
    return output


def subset(strokes, part=None):
    """Decimate along each edge into training and withheld spatial blocks."""
    edges, target, sigma = [], [], []
    for s in strokes:
        ok = s.valid.copy()
        if part is not None:
            ok &= (np.arange(len(ok))//5) % 2 == part
        if ok.sum() < 3:
            continue
        edges.extend([s.ends]*ok.sum())
        target.append(s.target[:, ok])
        capacity = min(float(ok.sum()), max(1., min(12., s.length/11.)))
        sigma.extend([s.sigma*np.sqrt(ok.sum()/capacity)]*ok.sum())
    need(target, "no_paired_integer_strokes")
    return lines.Lines(np.array(edges), np.concatenate(target, 1), np.asarray(sigma),
                       None, None, None)
