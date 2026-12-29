"""Freeze per-eye 6x6 light-detector sums over one certified burst.

No new image, exposure or disparity is constructed. The geometric evidence,
eight replay keys, actual endpoint and independent half checks stay unchanged.
"""
import numpy as np

from ...v19 import tracked_kernel, tracked_motion as motion
from ...panels import need
from .line_light import Guard


def block_medians(words):
    """The two packed uint16 sensor sums must never be ordered together."""
    need(len(words) == 8, "reference_burst")
    stacks = np.stack(words, axis=-1)
    need(stacks.dtype == np.uint32 and stacks.shape == (*tracked_kernel.SMALL, 8),
         "reference_layout")
    result = np.zeros(tracked_kernel.SMALL, dtype=np.uint32)
    for shift in (0, 16):
        samples = ((stacks >> shift) & 65535).astype(np.uint16)
        need(samples.max() <= 36*255, "reference_range")
        samples.sort(axis=-1)
        # Sum <= 18360. Round the central pair to the nearest possible
        # integer block sum (ties to even), before the existing 1/36 LUT.
        middle = np.rint(.5*(samples[..., 3]+samples[..., 4]))
        result |= middle.astype(np.uint32) << shift
    return result


class Prepared:
    """One-shot reduction. The endpoint, masks and all 8 tests remain live."""
    def __init__(self, raw):
        need(len(raw) == 8 and all(not f.flags.writeable for f in raw), "reference_burst")
        self.frames = tuple(raw)
        blocks = [tracked_kernel.Threshold(f).baseline for f in self.frames]
        self.endpoint = blocks[-1]
        self.middle = block_medians(blocks)
        self.middle.flags.writeable = self.endpoint.flags.writeable = False

    def take(self, raw, last):
        need(len(self.frames) == len(raw) == 8 and
             all(a is b for a, b in zip(raw, self.frames, strict=True)) and
             np.array_equal(self.endpoint, last), "different_light_burst")
        self.frames = ()
        return self.middle


def select(original, raw, rays, proposal, zones, *, prepared=None):
    """No search or adaptation on a new frame. Validate all eight now."""
    if type(original) is not Guard or original.packed is None:
        return original, "unchanged"
    need(len(raw) == 8, "reference_burst")
    alternate = Guard(raw[-1], rays, proposal, zones)
    if alternate.packed is None:
        return original, "unchanged"
    need(np.array_equal(alternate.packed.baseline, original.packed.baseline),
         "reference_endpoint")
    if prepared is None:
        words = [tracked_kernel.Threshold(f).baseline for f in raw[:-1]]
        middle = block_medians([*words, original.packed.baseline])
    else:
        need(type(prepared) is Prepared, "different_light_burst")
        middle = prepared.take(raw, original.packed.baseline)
    alternate.packed.baseline[:] = middle
    alternate.packed.baseline.flags.writeable = False
    # Original cold path checked every pair against the actual last one.
    # Any additional protected zones become permanent for this reference.
    alternate.fixed |= original.fixed
    try:
        for frame in raw:
            extra = alternate.before(frame)
            if extra is not None:
                alternate.fixed |= extra
        motion.disjoint(alternate.fixed, alternate.outline)
    except ValueError as exc:
        if str(exc) not in {"motion_at_object", "motion_near_object",
                            "broad_motion", "global_lighting_change"}:
            raise
        # No incoming challenge has been seen yet.
        return original, "incompatible"
    return alternate, "block_median"
