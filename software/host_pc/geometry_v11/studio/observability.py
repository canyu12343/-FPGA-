"""Optical room behind an observed rectangle. Guidance, never a shape prior.

Only use the observed four corners and the two camera centres. No assumed
thickness or class. A positive angle permits another face, it doesn't detect it.
"""
import math
import numpy as np


def _span(projected, size, front):
    # Projected vector points from each eye to the patch centre. Positive
    # offset at both eyes means the observer lies beyond the negative edge.
    room = np.array([projected-size*.5, -projected-size*.5])
    degrees = np.degrees(np.arctan2(room, front))
    eligible = room > 0.
    winner = int(np.argmax(degrees.min(axis=1)))
    return dict(edge=winner, margin_mm=float(room[winner].min()),
                angle=float(degrees[winner].min()),
                both=bool(eligible[winner].all()), any=bool(eligible.any()))


def view(face, cam):
    """First-order advice for turning the visible face around its vertical axis.

    Moving about the base of an unseen box also moves the patch centre. The
    instruction must therefore be re-evaluated from the next actual image.
    """
    xyz = np.asarray(face['corners'], float)
    baseline = float(cam['baseline_mm'])
    if (xyz.shape != (4, 3) or not np.isfinite(xyz).all() or
            xyz[:, 2].min() <= 0. or not 0. < baseline < 500.):
        return None
    center = xyz.mean(0)
    a = (xyz[1]+xyz[2]-xyz[0]-xyz[3])*.5
    b = (xyz[2]+xyz[3]-xyz[0]-xyz[1])*.5
    w, h = np.linalg.norm([a, b], axis=1)
    if min(w, h) < 2.:
        return None
    a /= w
    b /= h
    if a[0] < 0.:
        a = -a
    if b[1] < 0.:
        b = -b
    if abs(a@b) > .025:
        return None
    normal = np.cross(a, b)
    normal /= np.linalg.norm(normal)
    sight = center-np.array([[0.,0.,0.], [baseline,0.,0.]])
    depth = sight@normal
    if min(depth) <= 0.:
        return None
    x = sight@a
    lateral = _span(x, w, depth)
    upright = _span(sight@b, h, depth)
    result = dict(side=lateral, end=upright, angle_deg=0, away='',
                  common=bool(lateral['both'] or upright['both']))
    if abs(a[1]) > .25 or b[1] < .66 or normal[2] < .55:
        return result
    if max(upright['angle'], lateral['angle']) >= 12.:
        return result
    # Recommend an approximate turn, in 5-degree increments, to give at least
    # 18 degrees of stereo incidence on a perpendicular face while retaining
    # a clear frontal view. If the current position is nearly symmetric, the
    # sign is fixed in a small dead zone to avoid alternating instructions.
    sign = -1. if x.mean() < -.03*w else 1.
    for step in range(5, 56, 5):
        u = math.radians(step)*sign
        ca, sa = math.cos(u), math.sin(u)
        nx = x*ca+depth*sa
        nz = depth*ca-x*sa
        if np.min(nz) < .47*min(depth):
            break
        if _span(nx, w, nz)['angle'] >= 18.:
            result.update(away='right' if sign > 0 else 'left', angle_deg=step)
            break
    return result
