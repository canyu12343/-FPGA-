"""Exact native-cell selection for an isolated E99 fit on measured support."""
import ctypes as ct
from functools import lru_cache

import numpy as np

from .. import ground

CELLS = 54*20


@lru_cache(maxsize=1, typed=True)
def _lookup(fb, offset):
    # Follow NumPy's actual scalar promotion and strict range checks, including
    # when the calibration provides a NumPy scalar instead of a Python float.
    d = np.arange(65536, dtype="f")/64. - offset
    valid = ground.field_support.measurable(d, fb)
    values = d.astype(float)
    if not np.all(np.diff(values[valid]) > 0.):
        return None
    values[~valid] = np.nan
    values.flags.writeable = False
    return values


class Sampler:
    """One sampler per solve, shared by both half-windows and final check."""

    score = staticmethod(ground.score)

    def __init__(self, kernel, trace):
        self.kernel = kernel
        self.trace = trace

    def sample(self, evidence, slot, cam):
        if self.kernel is None:
            raise RuntimeError("expired_ground_trial")
        return _sample(self.kernel, self.trace, evidence, slot, cam)


def _sample(kernel, trace, evidence, slot, cam):
    q, mask = evidence.med[slot], evidence.pairs[slot]
    if (type(q) is not np.ndarray or type(mask) is not np.ndarray
            or q.shape != (480, 640) or mask.shape != q.shape
            or q.dtype != np.uint16 or mask.dtype != np.bool_
            or not q.flags.c_contiguous or not mask.flags.c_contiguous or not q.flags.aligned):
        trace["ground_backend"] = "reference_layout"
        return ground.sample(evidence, slot, cam)
    fb, offset = cam["fx"]*cam["baseline_mm"], cam["d_cx"]
    if not all(type(v) in (float, int, np.float32, np.float64) for v in (fb, offset)):
        trace["ground_backend"] = "reference_layout"
        return ground.sample(evidence, slot, cam)
    values = _lookup(fb, offset)
    if values is None:
        trace["ground_backend"] = "reference_layout"
        return ground.sample(evidence, slot, cam)
    trace.setdefault("ground_backend", "native")
    out = np.empty((3, CELLS), dtype=np.float64)
    occupied = ct.c_int()
    n = kernel(q.ctypes.data, q.size, mask.ctypes.data, mask.size,
               values.ctypes.data, values.size, out.ctypes.data, out.size, ct.byref(occupied))
    if not 0 <= n <= occupied.value <= CELLS:
        raise RuntimeError("invalid_sampler_result")
    ground.need(occupied.value >= 75, "sparse_confirmed_floor")
    ground.need(n >= 75, "sparse_confirmed_floor")
    return (*out[:, :n], np.random.default_rng(44013))
