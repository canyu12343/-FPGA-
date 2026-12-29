"""A binocular carton rim in front of an inset printed edge.

The eight training images are the only input. The 3 reserved live checks
remain independent. This diagnostic cannot grant measurement permission.
"""
import numpy as np

from geometry_v11.panels import need


def plane(x, theta, hinge, distance_code, focal):
    """Disparity in gravity-aligned coordinates, not raw rectified disparity."""
    c, s = np.cos(theta), np.sin(theta)
    l, r = c+s*hinge/focal, s-c*hinge/focal
    need(min(l, r) > 0, "inverted_wall")
    return distance_code*np.minimum((c+s*x/focal)/l, (s-c*x/focal)/r)


def responses(rectified):
    """Same-polarity rises or falls persistent across distinct heights."""
    need(rectified.shape[0] == 2 and rectified.shape[1] >= 12, "missing_heights")
    g = rectified[:, :, 8:].astype(float)-rectified[:, :, :-8]
    need(np.isfinite(g).all(), "nonfinite_edge")
    # Use the 98 grey levels of the original signed contrast score.
    whole = g.mean(1)
    direction = np.sign(whole[0])
    aligned = direction*whole
    bands = np.stack([part.mean(1) for part in np.array_split(g, 4, axis=1)], axis=1)
    shared = np.min(bands*direction, axis=0)
    enough = (shared > 0.).sum(0) >= 3
    coherent = np.all(aligned > .5*np.abs(g).mean(1), axis=0)
    score = np.minimum(aligned.min(0), np.median(shared, axis=0))/98.
    return np.pad(np.where(enough & coherent, score, 0.), 4)


def coincident(rows, x, u):
    """Reject two broad gradient shoulders meeting between displaced edges.

    The response uses a two-pixel derivative. Locate each eye's own local
    maximum, within the same neighbourhood and same contrast orientation.
    """
    i = int(np.argmin(abs(x-u)))
    if i < 12 or i >= len(x)-12:
        return False
    g = rows[:, :, i-4:i+13].astype(float)-rows[:, :, i-12:i+5]
    sign = np.sign(g[:, :, 8].mean())
    h = np.mean(sign*g, axis=1)
    if not np.isfinite(h).all():
        return False
    best = np.argmax(h, axis=1)
    if np.any((best == 0) | (best == 16)):
        return False
    values = h[np.arange(2), best]
    return bool(np.all(values > .18*98.) and np.ptp(x[i-8+best]) <= 1.)


def peaks(x, score, start, extent_limit, direction, margin):
    """Find subpixel optical maxima before testing limits. Never clip a peak."""
    ids = np.flatnonzero((score[1:-1] > score[:-2]) &
                         (score[1:-1] >= score[2:]) & (score[1:-1] > .18))+1
    a, b, c = score[ids-1], score[ids], score[ids+1]
    delta = .5*(a-c)/(a-2*b+c)
    u = x[ids]+delta*(x[ids+1]-x[ids])
    good = (abs(u-start) < margin) & (direction*(u-extent_limit) <= 0)
    return u[good]


def separates(virtual, pred, u, direction, top, height, step, radius):
    """Three height bands must see the same near wall and farther exterior."""
    x, y, q = virtual
    offset = direction*(x-u)
    near = (offset > radius) & (offset <= radius+3*step)
    far = (offset < -radius) & (offset >= -radius-3*step)
    compatible = abs(q-pred) < .5
    behind = q < pred-.5
    edges = top+np.linspace(.16, .8, 4)*height
    for lo, hi in zip(edges[:-1], edges[1:]):
        band = (y >= lo) & (y < hi)
        inside, outside = band & near, band & far
        if min(inside.sum(), outside.sum()) < 3:
            return False
        if (np.mean(compatible[inside]) <= .5 or np.mean(behind[outside]) <= .5
                or np.mean(compatible[outside]) >= .25):
            return False
    return True


def interior(profile, u, y, t, hinge, d):
    """Never accept a replicated pixel as an observed binocular edge.

    In rectified coordinates this straight vertical edge and both offset
    lines project to straight lines. Require the entire derivative footprint
    and its one-pixel neighbourhood to be inside both sensors.
    """
    c = profile.s.cam
    x = np.array([u-2., u+2.])
    h = np.array([np.min(y), np.max(y)])[:, None]
    rx, ry, rz = np.moveaxis(profile.rays(x, h), -1, 0)
    if not np.all(rz > .1):
        return False
    depth = plane(x, t, hinge, d, profile.f)
    sx = c["cx"]+profile.f*rx/rz
    ex = sx-(depth/rz+c["d_cx"])
    sy = c["cy"]+c["fy"]*ry/rz
    return all(np.all((v >= 1.) & (v < length-2.)) for v, length in (
        (sx, c["width"]), (ex, c["width"]), (sy, c["height"])))


def recover(profile, sides, *, evidence=None):
    """Keep an originally accepted end. Recover at most one vetoed end."""
    failed = [i for i, side in enumerate(sides) if not side["passes"]]
    need(len(failed) == 1, "no_single_missing_side")
    k = failed[0]
    side = sides[k]
    need(side["diagnosis"] == "best_removed_by_support", "no_rejected_inset")
    limits = profile.limits()
    need(abs(limits[k]-side["limit"]) < 1.e-9, "changed_limits")
    # Need an actual native bound rather than the missing-support fallback.
    start, direction = side["start"], side["inward"]
    need(direction*(limits[k]-start) < profile.margin, "missing_native_bound")
    t, hinge, d, _, _ = profile.rib([profile.l, profile.h])
    x = np.arange(np.floor(start-profile.margin-8), start+profile.margin+8, .25)
    v = np.linspace(.16, .8, min(111, int(profile.height*.66)))
    y = profile.t+v[:, None]*profile.height
    shift = plane(x, t, hinge, d, profile.f)
    need(np.all(shift > 0), "impossible_projection")
    # Measure both rectified images on the same physical wall. A global
    # median disparity can offset a distant edge by several columns.
    rows = np.stack([profile.image(i, x, y, shift) for i in (0, 1)])
    score = responses(rows)
    candidates = peaks(x, score, start, limits[k], direction, profile.margin)
    candidates = [u for u in candidates if coincident(rows, x, u)]
    need(len(candidates), "no_bilateral_rim")
    # Include independent background returns from the calibrated full view,
    # not just pixels selected as belonging to the foreground component.
    rays = profile.s.rays @ profile.basis.T
    visible = rays[:, 2] > .1
    uv = rays[visible]
    X, Y = (uv[:, :2]*profile.f/uv[:, 2, None]).T
    Q = profile.s.code[visible]/uv[:, 2]
    pred = plane(X, t, hinge, d, profile.f)
    hits = [u for u in candidates if interior(profile, u, y, t, hinge, d) and separates(
        (X, Y, Q), pred, u, direction, profile.t, profile.height, profile.s.step, profile.radius)]
    need(len(hits) == 1, "no_unique_depth_step")
    result = np.array([s["best"]["u"] for s in sides])
    result[k] = hits[0]
    if evidence is not None:
        i = int(np.argmin(abs(x-hits[0])))
        change = rows[:, :, i+4].astype(float)-rows[:, :, i-4]
        evidence.update(axis=k, location=float(hits[0]), sign=int(np.sign(change.mean())),
                        optical_peaks=len(candidates), depth_steps=len(hits))
    need(result[0] < hinge < result[1], "hinge_outside_box")
    return result
