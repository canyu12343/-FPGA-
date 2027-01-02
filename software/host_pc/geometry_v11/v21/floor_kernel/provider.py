"""Explicit V21 injection for E99 local cold fits, with the unmodified sampler.

No installation, process-global patches, frame retention, or dynamic build.
Call only when the optional native scorer is available and verified.
"""
from dataclasses import dataclass
from types import SimpleNamespace

from ...v20.reentry import ground, local
from ...v20.reentry.cold_math.tiles import Sampler
from . import prepare


@dataclass(frozen=True)
class Votes:
    sample: object
    score: object


class FasterGround:
    def __init__(self):
        self.scorer = prepare()

    def fit(self, evidence, cam, motion, *, numeric=None):
        # E99's two halves and final full-mask check keep their native
        # one-ray-per-cell sampling, source counters and failure semantics.
        if numeric is not None and type(numeric) is not Sampler:
            raise ValueError('unrecognized_sampler')
        draw = ground.sample if numeric is None else numeric.sample
        return ground.fit(evidence,cam,motion,numeric=Votes(draw,self.scorer))

    def delegate(self):
        # Bind for a single worker. Do not assign to local.ground.
        fields = {k:getattr(local,k) for k in local.__all__ if k!='ground'}
        return SimpleNamespace(**fields, ground=self)
