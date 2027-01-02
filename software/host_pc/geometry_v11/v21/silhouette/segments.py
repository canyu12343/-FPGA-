"""Find coherent supporting lines, with a single assignment per optical edge.

Tilt and translation are searched jointly. Each sample has bounded influence
so a high-contrast stripe crossing an edge is not enough to own the line.
"""
from dataclasses import dataclass
import cv2
import numpy as np

from ...joint import lines
from ...panels import need


@dataclass(frozen=True)
class Observations:
    index: np.ndarray
    eye: np.ndarray
    normal: np.ndarray
    point: np.ndarray
    weight: np.ndarray


def candidate(samples, p, t, radius, outer):
    direction = p[1]-p[0]
    length = float(np.linalg.norm(direction))
    n = direction[::-1]*[-1., 1.]/length
    # With integer offset indices, both ends can tilt independently.
    c = np.arange(-radius, radius+1)
    tilt = min(radius, int(np.ceil(.06*length)))
    lo, hi = np.meshgrid(c, c)
    good = np.abs(hi-lo) <= tilt
    lo, hi = lo[good], hi[good]
    positions = np.rint(lo[:, None]*(1.-t) + hi[:, None]*t).astype(int) + radius+3
    field = samples.astype('f')
    g = np.zeros_like(field)
    g[:, 2:-2] = (.65*(field[:, 3:-1]-field[:, 1:-3]) +
                  .35*(field[:, 4:]-field[:, :-4]))
    # Saturating scores and sign persistence, normalised by a local
    # intensity scale. A missing edge gets no fabricated measurement.
    strength = np.abs(g)
    texture = np.maximum(6., np.median(strength, axis=1)+3.)
    response = g / (texture[:, None]+strength)
    sample = response[np.arange(len(t)), positions]
    score = .65*np.mean(np.abs(sample), axis=1) + .35*np.abs(sample.mean(1))
    cost = .045*((lo/radius)**2+(hi/radius)**2)
    k = np.argmax(score-cost)
    if score[k] < .38:
        return None
    offset = lo[k]*(1.-t) + hi[k]*t
    ks = np.arange(-2, 3)
    bins = positions[k, :, None] + ks
    a = strength[np.arange(len(t))[:, None], bins].astype(float)
    radial = bins - (radius+3)
    # Local subpixel edge locations with a narrow symmetric window.
    amplitude = np.maximum(0., a - a.min(1)[:, None])
    q = (amplitude*radial).sum(1) / np.maximum(.1, amplitude.sum(1))
    keep = (np.abs(q-offset) < 1.8) & (np.max(a, axis=1) > 1.3*texture)
    if keep.sum() < .35*len(t) or np.ptp(t[keep]) < .5:
        return None
    design = np.c_[1.-t, t]
    support = keep.astype(float)
    for _ in range(3):
        w = support / (1.+((q-offset)/.7)**2)
        normal = design.T*w
        solution = np.linalg.solve(normal@design, normal@q)
        offset = design@solution
    if np.max(abs(solution)) > radius+.5:
        return None
    ends = p + solution[:, None]*n
    v = ends[1]-ends[0]
    norm = v[::-1]*[-1., 1.] / np.linalg.norm(v)
    power = float(score[k]*np.sqrt(w.mean())*np.sqrt(min(1., length/45.)))
    return norm, ends, power*(1. if outer else .65)


def observe(pose, cam, eyes):
    uv = lines.projection(pose.xyz, cam)
    ticks = np.linspace(.07, .93, 45)
    radius = int(np.clip(.055*np.ptp(uv[0, :, 0]), 5, 18))
    shoulder = np.arange(-radius-3, radius+4)
    found = []
    for eye, image in enumerate(eyes):
        need(image.ndim == 2 and image.dtype == np.uint8, 'invalid_eye')
        h, w = image.shape
        for a, b, outer in lines.visible(pose.xyz, cam):
            p = uv[eye, [a, b]]
            v = p[1]-p[0]
            size = np.linalg.norm(v)
            if size < 10.:
                continue
            n = v[::-1]*[-1., 1.]/size
            centers = p[0]+v*ticks[:, None]
            coords = centers[:, None, :] + shoulder[:, None]*n
            ok = ((coords >= 1.) & (coords <= [w-2., h-2.])).all((1, 2))
            if ok.sum() < 24:
                continue
            lum = cv2.remap(image, coords[ok].astype('f'), None, cv2.INTER_LINEAR)
            fit = candidate(lum, p, ticks[ok], radius, outer)
            if fit is not None:
                n, ends, power = fit
                found.extend((k, eye, n, pt, power) for k, pt in zip((a, b), ends))
    need(sum(o[1] == 1 for o in found) >= 6 and sum(o[1] == 0 for o in found) >= 6,
         'insufficient_lines')
    return Observations(*(np.array(q) for q in zip(*found)))
