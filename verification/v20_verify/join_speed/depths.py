"""Scoped visibility medians. Never substitute burst votes for raw lower medians."""
import numpy as np

from geometry_v11.v19 import burst_fast, flank_fast


class Depths:
    """Pass as depth_sampler to both unchanged visibility checks of one cold job.

    The enclosing cold slot must retain its two CRC checks and exclusive slab
    ownership. Only the median and coverage of exactly the same raw pixel are
    reusable. Every polygon, prediction and optical comparison is independent.
    """
    def __init__(self, raw):
        if type(raw) is not tuple or not burst_fast._packed(raw):
            raise RuntimeError("join_depth_layout")
        self.raw = raw
        self.state = np.zeros(640*480, "u1")
        self.value = np.empty(640*480, "f")
        self.requested = self.calculated = 0

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.raw = self.state = self.value = None

    def __call__(self, raw, x, y):
        if self.raw is None or raw is not self.raw or not burst_fast._packed(raw):
            raise RuntimeError("join_depth_owner")
        if (x.shape != y.shape or x.ndim != 1 or x.dtype != np.intp or y.dtype != np.intp
                or len(x) < 1 or x.min() < 0 or y.min() < 0 or x.max() >= 640 or y.max() >= 480):
            raise RuntimeError("join_depth_indices")
        at = y*640+x
        unseen = self.state[at] == 0
        self.requested += len(at)
        if unseen.any():
            ix = at[unseen]
            d, good = flank_fast.depths(raw, x[unseen], y[unseen])
            self.calculated += len(ix)
            self.value[ix] = d
            # Invalid samples are evidence too. Keep their exact returned
            # value, distinguishing insufficient coverage from an unseen ray.
            self.state[ix] = 1+good.astype("u1")
        return self.value[at], self.state[at] == 2
