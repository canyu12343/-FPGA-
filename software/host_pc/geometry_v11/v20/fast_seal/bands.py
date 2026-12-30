"""The two exterior tests in solid_evidence.outside, with fixed sampling sites.

The three poses and all candidate models use separate sampling geometry.
Trust and occupancy are always read from the current witness at those sites.
"""
from dataclasses import dataclass
import numpy as np

from ...joint import lines
from .. import wire


@dataclass(frozen=True)
class _Band:
    y: np.ndarray
    x: np.ndarray
    visible: np.ndarray
    near: np.ndarray

    def continues(self, q, trusted):
        obs = q[self.y, self.x].astype(float)/64.
        forward = (self.visible & trusted[self.y, self.x] & (obs > 0.) & (obs < 96.)
                   & (self.x-obs >= 3.) & (obs >= self.near))
        # Two strips, each eight samples wide. The two original strict
        # majority tests are exact integer comparisons. Half of a row
        # suffices for the span test, but half of a strip cannot pass.
        rows = forward.reshape(len(forward), 2, 8).sum(axis=2)
        mass = rows.sum(axis=0) > 4*len(rows)
        spans = 2*np.count_nonzero(rows >= 4, axis=0) > len(rows)
        return bool(np.all(mass & spans))


def _bands(model, cam, shape):
    h, w = shape
    v = np.asarray(model["corners"], float)
    uv = lines.projection(v, cam)[0]
    center = uv.mean(axis=0)
    fb = cam["fx"]*cam["baseline_mm"]
    offsets = np.arange(11, 27)
    for a, b, envelope in lines.visible(v, cam):
        if not envelope or a ^ b != 1:
            continue
        delta = uv[b]-uv[a]
        length = np.linalg.norm(delta)
        if not length > 6.:
            # Let the original path report the exact optical failure.
            return
        normal = delta[[1, 0]]*[1., -1.]/length
        if normal @ (uv[a]-center) < 0.:
            normal = -normal
        fraction = np.linspace(.25, .75, max(8, int(length*.5)))
        pos = uv[a]+fraction[:, None]*delta
        d = fb*((1.-fraction)/v[a, 2]+fraction/v[b, 2])+cam["d_cx"]
        xy = np.rint(pos[:, None, :]+offsets[:, None]*normal).astype(int)
        x, y = xy.transpose(2, 0, 1)
        valid = (x >= 3) & (x < w-3) & (y >= 3) & (y < h-3)
        yield _Band(y.clip(0, h-1), x.clip(0, w-1), valid, d[:, None]-.5)


class Sites:
    """Evaluate the unchanged reliability function only where a gate reads it."""

    def __init__(self, model, cam, old, inner):
        self.bands = tuple(_bands(model, cam, old.shape))
        if len(self.bands) != 2:
            return
        sites = old.faces + inner.faces + self.bands
        self.at = (np.concatenate([s.y.ravel() for s in sites]),
                   np.concatenate([s.x.ravel() for s in sites]))
        self.mask = np.zeros(old.shape, dtype=bool)

    def trust(self, q, flags):
        if len(self.bands) != 2:
            return wire.reliable(q, flags)
        # Every address read by either Probe or either band gets overwritten
        # for each separate witness. Duplicate addresses have the same value.
        self.mask[self.at] = wire.reliable(q[self.at], flags[self.at])
        return self.mask

    def border(self, q, reliable):
        left, right = (band.continues(q, reliable) for band in self.bands)
        return "object_continues" if left and right else None
