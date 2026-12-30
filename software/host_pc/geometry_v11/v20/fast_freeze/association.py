"""Same three independent print passes, with paired NCC scratch storage."""
from itertools import combinations

import cv2
import numpy as np

from ...panels import need
from .. import print_fast, translation
from ..faceprint import ties
from ..print_fast import matching

_X = np.tile(np.arange(-5, 6, dtype="f"), 11)
_Y = np.repeat(np.arange(-5, 6, dtype="f"), 11)
_X.flags.writeable = _Y.flags.writeable = False


def correlation(a, b, p, q):
    """Sample the same 121 uint8 values; retain float64 centering and norms."""
    if (p.dtype != np.float32 or q.dtype != np.float32 or
            a.dtype != np.uint8 or b.dtype != np.uint8):
        return ties.correlation(a, b, p, q)
    patches = np.empty((2, len(p), len(_X)), np.uint8)
    for image, xy, out in ((a, p, patches[0]), (b, q, patches[1])):
        # Separate float maps avoid broadcasting the full (n,121,2)
        # interleaved coordinate grid twice. Same interpolation and border.
        cv2.remap(image, xy[:, 0, None] + _X, xy[:, 1, None] + _Y, cv2.INTER_LINEAR,
                  dst=out, borderMode=cv2.BORDER_REPLICATE)
    values = patches.astype(float)
    values -= values.mean(axis=-1, keepdims=True)
    values /= np.maximum(11. * 2.5, np.linalg.norm(values, axis=-1, keepdims=True))
    return np.sum(values[0] * values[1], axis=-1)


def correspond(a, b, masks):
    """The original Shi–Tomasi, two LK directions, NCC and four robust fits."""
    h, w = a.shape
    if min(h, w) < 36:
        return None
    if a.shape not in masks:
        masks[a.shape] = matching.rectangle(a.shape)
    margin, limit, mask = masks[a.shape]
    corners = cv2.goodFeaturesToTrack(a, 120, .012, max(5, min(w, h) * .045),
                                      mask=mask, blockSize=5)
    if corners is None or len(corners) < 6:
        return None
    p = corners.reshape(-1, 2)
    q, fwd, _ = cv2.calcOpticalFlowPyrLK(a, b, p, None, **matching._LK)
    back, rev, _ = cv2.calcOpticalFlowPyrLK(b, a, q, None, **matching._LK)
    valid = ((fwd & rev).ravel().astype(bool)
             & (np.linalg.norm(p - back, axis=1) < .7)
             & (np.linalg.norm(p - q, axis=1) < 15.)
             & np.all((q >= margin - 2) & (q < limit + 2), axis=1))
    if valid.sum() < 6:
        return None
    p, q = p[valid], q[valid]
    strong = correlation(a, b, p, q) > .56
    if strong.sum() < 6:
        return None
    return matching._coherent(p[strong], q[strong], w, h)


class Ground(print_fast.Ground):
    """Per-pass charts and masks only. Never reuse points across solves."""

    def print_net(self, p, cam, eyes, *, checkpoint=None):
        state = self.print_state(p)
        floor = translation.Ground(self.layout, self.tangent, self.above)
        need(np.allclose(floor.vertices(state), self.vertices(p), atol=1.e-6, rtol=0.),
             "translation_conversion")
        if checkpoint is not None:
            checkpoint()
        unit = ties.axes(ties.normaliser(floor.layout), state[:9])
        local = floor.local(state)
        planes, groups, charts = [], {}, {}
        for view, pose in enumerate(local):
            for plane in ties.heads(pose, cam, unit):
                if plane.view == view:
                    key = plane.axis, plane.eye, plane.side
                    groups.setdefault(key, []).append(len(planes))
                    planes.append(plane)
                    if plane.axis not in charts:
                        charts[plane.axis] = ties.chart(state[:9], plane.axis, cam)
        masks, pairs = {}, []
        for (axis, _, _), indices in groups.items():
            extent, scale = charts[axis]
            maps, patches = {}, {}
            for i in indices:
                if checkpoint is not None:
                    checkpoint()
                z = planes[i]
                maps[i] = ties.frame(z, local[z.view], unit, self.layout.vertical) @ scale
                pixels = cv2.warpPerspective(eyes[z.view][z.eye], maps[i], extent,
                                             flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
                patches[i] = (pixels, z.slope)
            for i, j in combinations(indices, 2):
                if planes[i].view == planes[j].view:
                    continue
                if checkpoint is not None:
                    checkpoint()
                pair = correspond(*matching.aligned(patches[i], patches[j]), masks)
                if pair is not None:
                    pairs.append(ties.Transfer(i, j, print_fast._coordinates(pair[0], maps[i]),
                                               print_fast._coordinates(pair[1], maps[j])))
        pairs.sort(key=lambda t: (t.source, t.dest))
        if checkpoint is not None:
            checkpoint()
        return translation.Network(floor, planes, pairs)
