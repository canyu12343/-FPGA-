"""Recover straight edges jointly over a short pencil of possible projected lines.

A coherent step across the whole segment matters more than a single dark
barcode. The second pass fits the two eyes independently near the surviving
line. Missing lines give zero observations, never points on the seed model.
"""
from dataclasses import dataclass
import numpy as np

from ...joint import lines
from ...panels import need


@dataclass(frozen=True)
class Traces:
    pair: np.ndarray
    eye: np.ndarray
    target: np.ndarray
    weight: np.ndarray
    outer: np.ndarray

    def distance(self, projected):
        a = projected[self.eye, self.pair[:, 0]]
        b = projected[self.eye, self.pair[:, 1]]
        tangent = b-a
        normal = tangent[:, ::-1] * [-1., 1.]
        return np.sum((self.target-a)*normal, 1) / np.maximum(np.linalg.norm(normal, axis=1), 1.)


def search(score, radius, delta, upright, length):
    """Maximise a line integral. Offsets are in px at the two endpoints."""
    n = score.shape[1]
    x = np.linspace(.09, .91, n)
    # Work in midpoint and change from one end of a line to the other.
    # Uprights share a vanishing point. Limit tilt on short lines.
    moves = np.arange(-radius, radius+.2, .5)
    tilt = np.floor(np.minimum(length*.2, 2.*radius))
    tilt[upright] = np.minimum(tilt[upright], 2.)
    maximum = int(tilt.max())
    # Only the common angular change needs to be enumerated. All parallel
    # offsets, all edges and both cameras were already sampled together.
    center = score.shape[-1]//2
    idx0 = np.rint(moves/delta).astype(int)+center
    energy = []
    t = np.arange(n)
    for slope in range(-maximum, maximum+1):
        index = idx0[None, :] + np.rint((x[:, None]-.5)*slope/delta).astype(int)
        ok = (index.min(0) >= 0) & (index.max(0) < score.shape[-1])
        index = index.clip(0, score.shape[-1]-1)
        val = score[:, t[:, None], index]
        # Some foreground/background pairs reverse contrast midway along the
        # edge. Still require spatial support, not a few large gradients.
        coherence = .58*np.abs(val.mean(1)) + .42*np.abs(val).mean(1)
        cost = .06*((moves/radius)**2+.25*(slope/radius)**2)
        energy.append(np.where(ok[None] & (abs(slope) <= tilt[:, None]),
                               coherence-cost, -np.inf))
    grid = np.stack(energy, axis=1).reshape(len(score), -1)
    best = np.argmax(grid, 1)
    shift = moves[best % len(moves)]
    change = best//len(moves) - maximum
    return shift[:, None]+change[:, None]*(x[None]-.5), np.max(grid, 1)


def observe(eyes, vertices, cam, radius):
    need(2. <= radius <= 13., 'search_radius')
    features = np.asarray(lines.visible(vertices, cam), int)
    need(len(features) >= 4, 'no_edges')
    edges = features[:, :2]
    xyz = vertices[edges]
    sample = np.linspace(.09, .91, 37)
    world = xyz[:, :1] + sample[None, :, None]*(xyz[:, 1:]-xyz[:, :1])
    nominal = lines.projection(world, cam)
    uv = lines.projection(vertices, cam)[:, edges]
    tangent = uv[:, :, 1]-uv[:, :, 0]
    length = np.linalg.norm(tangent, axis=2)
    normal = tangent[..., ::-1] * [-1., 1.] / np.maximum(length[..., None], 1.)
    delta = .5
    scan = np.arange(-radius-2., radius+2.1, delta)
    points = nominal[..., None, :] + normal[:, :, None, None, :]*scan[:, None]
    h, w = eyes[0].shape
    legal = np.all((points > 1.) & (points < [w-2., h-2.]), axis=-1)
    signal = np.stack([lines.sample(img, grid) for img, grid in zip(eyes, points)])
    # A printed rule generates two opposing transitions. A physical step
    # often maintains its sign across a wider strip. Compare net change to
    # total variation on both sides. Keep the narrow derivative for location.
    step = .5*(signal[..., 4:]+signal[..., 3:-1]-signal[..., 1:-3]-signal[..., :-4])
    padded = np.pad(signal, ((0,0), (0,0), (0,0), (4,4)), mode='edge')
    variation = np.cumsum(np.abs(np.diff(padded, axis=-1)), axis=-1)
    net = padded[..., 12:]-padded[..., :-12]
    total = variation[..., 11:]-np.pad(variation[..., :-12],
            ((0,0), (0,0), (0,0), (1,0)))
    consistency = np.clip(np.sign(step)*net/(total+3.), 0., 1.)
    keep = legal[..., 4:] & legal[..., :-4]
    contrast = step / np.sqrt(12.**2+step**2) * (.18+.82*consistency)
    sign = np.sign(contrast[0])
    joint = np.minimum(abs(contrast[0]), abs(contrast[1]))*sign
    joint *= (step[0]*step[1] > 0.) & keep.all(0)
    off, value = search(joint, radius, delta, (edges[:, 0]^edges[:, 1])==1, length.min(0))
    band = scan[2:-2]
    # Suppress duplicated votes on unresolved parallel contours.
    merge = np.zeros(off.shape, bool)
    measured = nominal + normal[:, :, None, :]*off[None, ..., None]
    for i in range(len(edges)):
        peer = (np.abs(normal[0] @ normal[0, i]) > .96)
        peer[i] = False
        for j in np.flatnonzero(peer):
            xy = measured[0, i]-measured[0, j, :1]
            gap = np.abs(xy @ normal[0, j])
            u = xy @ tangent[0, j] / max(length[0, j]**2, 1.)
            merge[i] |= (gap < 2.3) & (u > -.04) & (u < .9)
    close = np.abs(band-off[..., None]) <= 1.3
    peak = np.argmax(np.where(close[None] & keep, abs(step), -1.), -1)
    idx = np.clip(peak[..., None]+np.arange(-1, 2), 0, len(band)-1)
    lip = np.take_along_axis(step, idx, axis=-1)
    a, b, c = np.moveaxis(np.abs(lip), -1, 0)
    shift = np.clip(.5*(a-c)/np.minimum(a+c-2.*b, -1.e-5), -.5, .5)
    sub = band[peak]+delta*shift
    mask = ((b >= 5.) & (peak > 0) & (peak < len(band)-1)
            & np.take_along_axis(keep, peak[..., None], axis=-1)[..., 0]
            & (np.abs(sub-off) < 1.4) & (a <= b) & (c <= b))
    paired = ((lip[0, ..., 1]*lip[1, ..., 1] > 0.) & mask.all(0)
              & (np.abs(sub[0]-sub[1]) < 1.6) & ~merge)
    count = paired.sum(1)
    present = (value >= .16) & (length.min(0) >= 8.) & (count >= 8)
    good = present[:, None] & paired
    need(present.sum() >= 3, 'unresolved_edges')
    i, t = np.nonzero(good)
    weight = np.sqrt(np.minimum(1., value[i] * 1.7) / count[i])
    target = nominal[:, i, t]+normal[:, i]*sub[:, i, t, None]
    obs = Traces(np.tile(edges[i], (2, 1)), np.repeat([0, 1], len(i)),
                 target.reshape(-1, 2), np.tile(weight, 2), np.tile(features[i, 2], 2))
    quality = dict(retained=int(present.sum()), boundary=int((present*features[:, 2]).sum()),
                   median_shift=float(np.median(abs(sub[:, i, t]))))
    return obs, quality
