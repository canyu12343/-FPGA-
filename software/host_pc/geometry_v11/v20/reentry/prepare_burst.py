"""Owner-local scratch for one verified, immutable discovery burst.

Pure reductions only. No geometry, exclusion, acceptance or prior track
can enter this object. Discarded unconditionally with the request.
"""
from time import perf_counter
import numpy as np

from ...v19 import burst_fast, tracked_kernel
from . import exposure_reference


class Prepare:
    def __init__(self, raw, trace):
        self.raw = tuple(raw)
        self.trace = trace
        self.votes = self.light = None

    def run(self, checkpoint):
        checkpoint("prepare_votes")
        start = perf_counter()
        if burst_fast.connect() is not None and burst_fast._packed(self.raw):
            # Accumulate native Q6 before the child returns the verified
            # exclusion. Nothing may inspect these counts as geometry yet.
            self.votes = burst_fast.evidence(self.raw)
            self.trace["prepare_votes_ms"] = 1000.*(perf_counter()-start)
        checkpoint("prepare_light")
        if tracked_kernel.library() is not None:
            start = perf_counter()
            self.light = exposure_reference.Prepared(self.raw)
            self.trace["prepare_light_ms"] = 1000.*(perf_counter()-start)
        checkpoint("prepared")

    def consume(self, raw, zones):
        # The caller has verified CRCs again and checked the returned
        # protected region against the proposed box in both eyes.
        if (len(raw) != 8 or len(self.raw) != 8 or
                any(a is not b for a, b in zip(raw, self.raw, strict=True))):
            raise RuntimeError("different_prepared_exposure")
        self.raw = ()
        ev, self.votes = self.votes, None
        if ev is None:
            return burst_fast.evidence(raw, zones)
        if zones is not None:
            if zones.excluded.dtype != np.bool_ or zones.excluded.shape != (480, 640):
                raise RuntimeError("invalid_prepared_mask")
            burst_fast.exclude(ev, zones.excluded)
        return ev
