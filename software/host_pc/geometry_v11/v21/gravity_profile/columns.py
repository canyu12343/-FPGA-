"""Disparity profiles in a gravity-aligned virtual camera.

The virtual camera changes coordinates of measured rays only. It never
interpolates a disparity image or fills an eye from a fitted box.
"""
from dataclasses import dataclass
import cv2
import numpy as np

from ...panels import need, unit


@dataclass(frozen=True)
class Support:
    cam: dict
    n: np.ndarray
    h: float
    f: float
    fb: float
    right: np.ndarray
    ahead: np.ndarray
    sigma: float

    @classmethod
    def make(cls, cam, normal, h, scatter):
        n = np.array(normal, float)
        f = float(cam['fx'])
        need(n.shape == (3,) and abs(np.linalg.norm(n)-1.) < 1e-5 and n[1] < -.55
             and np.isfinite(h) and h > 0. and f > 0. and cam['baseline_mm'] > 0.
             and np.isfinite(scatter) and scatter >= 0., 'missing_floor')
        right = unit(np.cross([0., 0., 1.], n))
        return cls(cam, n, float(h), f, f*cam['baseline_mm'], right, unit(np.cross(n, right)),
                   float(max(1./64., scatter)))

    def rays(self, x, y):
        # Optical rays with unit Z, projected on the level coordinate frame.
        u, v = (x-self.cam['cx']) / self.f, (y-self.cam['cy']) / self.cam['fy']
        def dot(k):
            return k[0]*u + k[1]*v + k[2]
        return dot(self.right), dot(-self.n), dot(self.ahead)

    def foreground(self, q, valid):
        need(q.dtype == np.uint16 and q.ndim == 2 and valid.shape == q.shape
             and valid.dtype == bool and q.shape == (self.cam.get('height', 480),
                                                       self.cam.get('width', 640)), 'bad_q6')
        y, x = (np.arange(s, dtype=np.float32) for s in q.shape)
        down = self.rays(x[None, :], y[:, None])[1]
        disparity = q.astype(np.float32) / 64. - self.cam['d_cx']
        expected = (self.fb/self.h) * down
        diff = disparity - expected
        ok = valid & (q > 0) & (q < 6144) & (disparity > 2.) & (x[None, :] >= q/64. + 5.)
        above = ok & (diff > max(3.5*self.sigma, .13)) & (diff > .025 * disparity)
        # Samples without support below them cannot nominate a box by themselves.
        return above, ok & (np.abs(diff) <= max(2.5*self.sigma, .12))


def patches(mask, floor):
    """Locate occupied regions. Closing is for connectivity only."""
    h, w = mask.shape
    r = max(1, w // 450)
    kern = np.ones((2*r+1, 2*r+1), np.uint8)
    linked = cv2.morphologyEx(mask.view('u1'), cv2.MORPH_CLOSE, kern, iterations=2)
    _, labels, stats, _ = cv2.connectedComponentsWithStats(linked)
    found = []
    for k in np.argsort(-stats[1:, 4])[:20] + 1:
        x, y, dx, dy, area = map(int, stats[k])
        if area < 165 or min(dx, dy) < 10 or area < .14*dx*dy:
            continue
        if min(x, y, w-x-dx, h-y-dy) < 4:
            continue
        region = labels[y:y+dy, x:x+dx] == k
        py, px = np.nonzero(mask[y:y+dy, x:x+dx] & region)
        if len(px) < max(145, .10*dx*dy):
            continue
        # A visible strip of supporting surface is required near the feet.
        foot = floor[y+dy:min(h, y+dy+max(14, dy//5)), x:x+dx]
        if not foot.size or foot.mean() < .065:
            continue
        found.append((len(px), px+x, py+y))
    need(found, 'no_supported_component')
    found.sort(key=lambda sample: -sample[0])
    if len(found) > 1:
        need(found[1][0] < .25*found[0][0], 'multiple_foregrounds')
    return found[0][1:]


@dataclass(frozen=True)
class Columns:
    s: Support
    # Bearing, downward slope and normalized disparity of the native samples
    u: np.ndarray
    v: np.ndarray
    d: np.ndarray
    # One wall estimate and one upper silhouette per occupied bearing
    x: np.ndarray
    wall: np.ndarray
    top: np.ndarray
    ends: np.ndarray

    @classmethod
    def read(cls, s, q, valid):
        x, y = patches(*s.foreground(q, valid))
        a, b, z = s.rays(x, y)
        need(np.min(z) > .22, 'grazing')
        u, v, d = a/z, b/z, (q[y, x]/64. - s.cam['d_cx'])/z
        cols = np.rint(u*s.f).astype(int)
        order = np.lexsort((v, cols))
        idx, first, count = np.unique(cols[order], return_index=True, return_counts=True)
        live = count >= max(4., .20*np.percentile(count, 75))
        idx, first, count = idx[live], first[live], count[live]
        need(len(idx) >= 15 and len(idx) > .60*np.ptp(idx), 'sparse_silhouette')
        # Isolated end columns from unrelated clutter must not set the width.
        need(np.diff(idx).max() <= max(5., .08*np.ptp(idx)), 'broken_silhouette')
        x0 = idx / s.f
        ends = (idx[[0, -1]] + np.array([-.5, .5])) / s.f
        # Quantiles in the lower half are largely independent of the top plane.
        quantiles = np.linspace(.55, .90, 9)
        wall_idx = order[first[:, None] + np.floor(count[:, None]*quantiles).astype(int)]
        wall = np.median(d[wall_idx], axis=1)
        # Second order statistic to suppress isolated lifted foreground specks.
        first2 = order[first[:, None]+np.arange(3)]
        height = (v[first2[:, 1]] - 1.5*np.median(np.diff(v[first2], axis=1), axis=1))
        keep = (cols >= idx[0]) & (cols <= idx[-1])
        ids = np.flatnonzero(keep)
        if len(ids) > 4000:
            ids = ids[np.linspace(0, len(ids)-1, 4000).astype(int)]
        return cls(s, u[ids], v[ids], d[ids], x0, wall, height, ends)
