"""Resolve one ambiguous centre lattice using the current native LIVE planes.

No temporal interpolation or stored measurements. A split can keep an
already active lock, never create a request or repair a retired generation.
"""
import cv2
import numpy as np

from .. import wire
from . import coverage


def _connected(surface, q, conf, zones, first, second):
    """Look for a path of native, adjacent, depth-compatible samples.

    Crop to one band *before* expanding its three bit masks. Coordinates
    for disparity, confidence and support all stay in the original frame.
    No visual fill or resampling of missing disparity is involved.
    """
    x, y, w, h = cv2.boundingRect(zones.view("u1"))
    if not w or not h:
        return False

    def expand(bits):
        crop = bits[y:y+h, x:x+w]
        return cv2.resize(crop.view("u1"), (8*w, 8*h), interpolation=cv2.INTER_NEAREST).view(bool)

    zones, first, second = expand(zones), expand(first), expand(second)
    view = np.s_[8*y:8*(y+h), 8*x:8*(x+w)]
    raw = q[view]
    ok = wire.reliable(raw, conf[view])
    coarse = surface.level
    dx = (coarse[0, 1] - coarse[0, 0])/8.
    dy = (coarse[1, 0] - coarse[0, 0])/8.
    u = np.arange(8*x, 8*(x+w), dtype=np.float32)
    v = np.arange(8*y, 8*(y+h), dtype=np.float32)
    ground = coarse[0, 0] + (v[:, None]-4)*dy + (u-4)*dx
    disp = raw.astype(np.float32)/64.
    ok &= (u - disp >= 5.)
    disp -= surface.cam["d_cx"]
    ok &= (disp > 2.) & (disp-ground > max(.55, 6.*surface.resid)) & zones
    # Fixed median seed inside the first component, with no retries.
    eligible = np.flatnonzero(ok & first)
    if len(eligible) < 40:
        return False
    sy, sx = divmod(int(eligible[len(eligible)//2]), ok.shape[1])
    flood = np.pad((~ok).view("u1"), 1, constant_values=1)
    gap = float(np.clip(surface.slope/8. + 4*surface.resid, .8, 1.6))
    flags = 8 | cv2.FLOODFILL_MASK_ONLY | (2 << 8)
    cv2.floodFill(disp, flood, (sx, sy), 0., gap, gap, flags)
    connected = flood[1:-1, 1:-1] == 2
    for area in first, second:
        support = np.count_nonzero(connected & area)
        if support < max(40, .61*np.count_nonzero(area)):
            return False
    return True


def _sections(first, second):
    """Cut *along* the seam. A tether must not justify joining two boxes.

    Estimate the split direction from the two current centroids. Require
    two non-overlapping connecting paths in the shared span, separated by
    at least one full coarse cell. Neither path gets the other half.
    """
    one, two = (np.argwhere(a).astype(np.float32) for a in (first, second))
    dr, dc = two.mean(axis=0) - one.mean(axis=0)
    length = float(np.hypot(dr, dc))
    if length < 1.:
        return ()
    axis = np.array([dc, -dr], np.float32)/length
    a, b = one@axis, two@axis
    lo, hi = max(a.min(), b.min()), min(a.max(), b.max())
    if hi-lo < 6.:
        return ()
    y, x = np.ogrid[:first.shape[0], :first.shape[1]]
    position = y*float(axis[0]) + x*float(axis[1])
    middle = (lo+hi)*.5
    return ((position >= lo) & (position < middle-.5),
            (position <= hi) & (position > middle+.5))


def maintain(surface, anchor, witness, parts, preview, q, conf):
    """Return the current change test or None. No accepted box is created."""
    from . import STEP, Body, S, difference, opposed_depth
    if STEP != 8 or witness is None or len(parts) != 2 or anchor is None:
        return None
    mask = parts[0][2] | parts[1][2]
    image = cv2.resize(preview, (640, 360), interpolation=cv2.INTER_AREA)
    raw = q[S]
    new = Body(cv2.boundingRect(mask.view("u1")), mask, raw, image)
    shift = difference(anchor, new)
    if not shift.steady or opposed_depth(anchor, new):
        return None
    # Two non-dominant regions may also indicate two separate objects.
    # Both require distributed overlap, disparity and optical motion on
    # their own, never a pooled median that can hide one moving component.
    for _, rect, region in parts:
        common = anchor.occupancy & region
        if not difference(Body(rect, common, anchor.q, anchor.preview),
                          Body(rect, region, raw, image)).steady:
            return None
    current = coverage.collect(surface, new, q, conf, STEP)
    if not coverage.agrees(witness, current, anchor.occupancy, mask):
        return None
    # Restrict paths to the common silhouette plus a single cell of
    # boundary tolerance. Do not take a route through the background.
    same = (mask & anchor.occupancy).view("u1")
    zones = cv2.dilate(same, np.ones((3, 3), "u1")).view(bool)
    halves = _sections(parts[0][2], parts[1][2])
    if len(halves) != 2:
        return None
    for band in halves:
        if not _connected(surface, q, conf, zones & band, parts[0][2] & band, parts[1][2] & band):
            return None
    return shift
