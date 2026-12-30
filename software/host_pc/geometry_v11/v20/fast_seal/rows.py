"""Row-major binocular support for upright.window without a dense image grid.

Each convex face yields one horizontal run per row in each eye. The right
column corresponding to integer x is x - rint(disparity(x, y)). The disparity
is affine on a plane, so the integer map is monotone for slope strictly below
one. Certify the crossings using the original inequalities and rounding. The
reference handles uncertain numerical cases, including near half-pixel ties.
"""
import numpy as np

from ... import panels
from ...joint import lines
from .. import hd_probe as hd
from ..upright import window


class _Dense(Exception):
    """Use the original scan, preserving all original failures."""


def _limits(quad, y, ex, width):
    """Intersect the four half-spaces, with inclusive integer endpoints."""
    center = quad.mean(axis=0)
    normals = []
    for a, b in zip(quad, np.roll(quad, -1, axis=0), strict=True):
        perp = np.array([a[1]-b[1], b[0]-a[0]])
        normals.append(perp*np.sign(perp @ (center-a)))
    nx, ny = np.asarray(normals).T[:, :, None]
    ax, ay = quad.T[:, :, None]
    dy = (y-ay)*ny
    threshold = abs(nx)*ex + abs(ny)*5.
    # In increasing inward direction, a half-space passes from false to
    # true once. The rounded intercept only proposes the adjacent test pair.
    direction = np.sign(nx)
    guess = np.rint(ax + (threshold-dy)/np.where(nx == 0., 1., nx))
    guess = np.clip(guess, 0, width-1)
    inside = (guess-ax)*nx + dy >= threshold
    neighbor = guess + np.where(inside, -direction, direction)
    other = (neighbor-ax)*nx + dy >= threshold
    if (np.any((nx == 0.) & (ny == 0.)) or
            np.any((nx != 0.) & (inside == other) & (neighbor >= 0) & (neighbor < width))):
        raise _Dense
    boundary = (guess + np.where(inside, 0., direction)).astype(int)
    lo = np.where(nx > 0., boundary, 0).max(0)
    hi = np.where(nx < 0., boundary, width-1).min(0)
    hi[np.any((nx == 0.) & ~inside, axis=0)] = -1
    return lo, hi


def _project(x, y, cam, axis, plane):
    rays = panels.rays(np.column_stack((x, y)), cam)
    inverse = (rays @ axis)/plane
    pred = cam["fx"]*cam["baseline_mm"]*inverse + cam["d_cx"]
    return rays, inverse, pred


def _joint(left, right, cam, axis, plane):
    """Return row, first column and cumulative number of stereo samples."""
    p = np.ceil(left.min(0)).astype(int)
    q = np.floor(left.max(0)).astype(int)
    y = np.arange(p[1], q[1]+1)
    width = cam["width"]
    lo, hi = _limits(left, y, 5., width)
    lo, hi = np.maximum(lo, p[0]), np.minimum(hi, q[0])
    a, b = _limits(right, y, 6., width)
    use = (hi >= lo) & (b >= a)
    if not np.any(use):
        return None
    y, lo, hi = y[use], lo[use], hi[use]
    # Watch the conditioning of the inverse x map. The error margins here
    # only dispatch to the reference implementation. They accept no pixel.
    if not abs(plane) > .25:
        raise _Dense
    factor = cam["fx"]*cam["baseline_mm"]/plane
    slope = factor*axis[0]/cam["fx"]
    if not 1.-slope > 1.e-5:
        raise _Dense
    offset = (factor*((y-cam["cy"])/cam["fy"]*axis[1]+axis[2])
              - cam["cx"]*slope + cam["d_cx"])
    if (abs(factor)*(1.+width/cam["fx"]+cam["height"]/cam["fy"]) > 1.e6
            or not np.isfinite(offset).all()):
        raise _Dense
    # Locate the first x reaching the lower bound, and the first x one
    # beyond the upper bound. This also handles a skipped right column.
    target = np.stack((a[use], b[use]+1))
    guess = np.rint((target-.5+offset)/(1.-slope))
    guess = np.clip(guess, lo-1, hi+1).astype(int)
    probes = guess[:, None, :] + np.array([-1, 0, 1])[None, :, None]
    _, _, pred = _project(probes.ravel(), np.tile(y, 6), cam, axis, plane)
    rounded = np.rint(pred)
    if np.any(abs(pred-rounded) >= .5-1.e-8):
        raise _Dense
    reached = probes-rounded.reshape(probes.shape) >= target[:, None, :]
    before, here, after = reached.transpose(1, 0, 2)
    if np.any(((guess > lo) & here & before) | ((guess < hi) & ~here & ~after)):
        raise _Dense
    lower, stop = np.clip(guess + ~here, lo, hi+1)
    lengths = np.maximum(0, stop-lower)
    return y, lower, lengths.cumsum(), lengths


def _support(model, cam):
    solid = hd.geometry(model, cam)
    pts = np.asarray(solid["corners"])
    left, right = np.asarray(solid["left"]), np.asarray(solid["right"])
    visible = lines.facing(pts, cam)
    axes, lens = lines.basis(pts)
    faces, count = [], {}
    for axis, bit in enumerate(lines.BITS):
        if not visible[:, axis].any():
            continue
        a, b = lines.BITS[lines.BITS != bit]
        start = bit if visible[1, axis] else 0
        ids = start + np.array([0, a, a+b, b])
        normal = axes[axis]
        plane = normal @ pts[start]
        rows = _joint(left[ids], right[ids], cam, normal, plane)
        scale = count[axis] = 0 if rows is None else int(rows[2][-1])
        if scale < 12:
            continue
        y, lo, cumulative, lengths = rows
        # Equivalent to indexing flatnonzero(both) in the original raster.
        rank = np.rint(np.linspace(0, scale-1, min(scale, 768))).astype(int)
        row = np.searchsorted(cumulative, rank, side="right")
        x = lo[row] + rank - (cumulative-lengths)[row]
        y = y[row]
        rays, d, pred = _project(x, y, cam, normal, plane)
        local = ((rays/d[:, None]-pts[start]) @ axes.T)/lens
        cells = np.clip((local[:, np.arange(3) != axis]*4.).astype(int), 0, 3)
        faces.append(hd._Face(axis, y, x, pred, cells[:, 0]*4+cells[:, 1]))
    return hd.Probe((cam["height"], cam["width"]), cam["d_cx"], tuple(faces), "walls"), count


def support(model, cam, *, stats=None):
    """Drop-in replacement for upright.window.support. No measured Q6 inputs."""
    try:
        result = _support(model, cam)
    except _Dense:
        if stats is not None:
            stats["dense"] = stats.get("dense", 0) + 1
        return window.support(model, cam)
    if stats is not None:
        stats["rows"] = stats.get("rows", 0) + 1
    return result
