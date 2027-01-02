"""Overlap speculative lid search with the two independent floor checks.

Only for an immutable, transport-verified stationary VGA burst. Nothing may
consume either candidate until both floor checks and both searches finish.
Delegates tracking and publication to nobody. Each request owns its data.
"""
from time import perf_counter
import zlib

import numpy as np

from ... import measure
from ...field_lab import solve
from ...joint import current
from ...optics import native
from ...panels import need
from ...quality import solid_evidence, visibility
from ...v19 import acquire, burst_fast, cold_extra, cold_seed, flank_fast, track_seed
from ...v19.work_cut import uninterrupted
from ...v20.reentry import cold_math, parallel_nomination as channel
from .. import floor_kernel, paired_cold
from . import ground


def _wall(chart, ev, frames, kernels, checkpoint):
    nominee = cold_seed.prepare(chart,ev.eyes)
    _,probe = cold_seed.probes(nominee,grouped=True)
    if probe is None or not cold_math.attach(nominee,kernels):
        raise RuntimeError('no_side_backend')
    return solve.shot(lambda:track_seed.pairs(nominee,ev,frames,probes=probe,
                                              checkpoint=checkpoint))


def _confirm(chart, ev, frames, model, trace, checkpoint):
    fit = current.Refit(chart, ev.eyes, *ev.observed, model)
    acquire.half_check(trace, ev, fit)
    checkpoint('halves')
    visibility.check(frames, chart.cam, model, depth_sampler=flank_fast.depths)
    solid_evidence.check(model, chart.cam, ev.eyes, ev.observed, refit=fit)
    checkpoint('native')
    return acquire.Initial(chart, ev, model, fit, trace)


class Session(paired_cold.Session):
    """Reuse the helper's lifetime and fail-closed transport from paired_cold."""

    def __init__(self):
        super().__init__()
        self.score = floor_kernel.prepare()
        self.kernels = cold_math.load()
        if self.kernels is None:
            raise RuntimeError('missing_point_and_strip_kernels')

    def _exchange(self, chart, ev, parent, trace):
        # Parent returns (floor veto, side answer). A floor veto MUST NOT be
        # interpreted as a failed side search; a usable lid would then win.
        started = perf_counter()
        try:
            for dst,src in zip(channel._planes(self._buf),(*ev.observed,*ev.eyes),strict=True):
                if src.shape!=dst.shape or src.dtype!=dst.dtype:
                    raise RuntimeError('unexpected_plane')
                np.copyto(dst,src,casting='no')
            self._ticket += 1
            tag = (self._ticket,zlib.crc32(self._buf),True)
            self._pipe.send((tag,chart))
            veto,sides = parent()
            status,lid,child_ms = channel._reply(self._pipe,'lid',tag)
            channel._check(self._buf,tag)
            if status!='ok':
                raise RuntimeError('lid_helper_'+status)
            trace['worker_ms'] = child_ms
        except BaseException:
            self._shutdown()
            raise
        self._wipe()
        trace['overlap_ms'] = (perf_counter()-started)*1000.
        if veto is not None:
            raise veto
        if not trace.get('floor_observed') or not isinstance(sides,dict):
            raise RuntimeError('unchecked_floor')
        return paired_cold.reduce_ordered(lid,sides,trace)

    def cold(self, frames, cam, *, trace=None, checkpoint=uninterrupted):
        """Use acquire.reviewed separately for the final second geometry pass."""
        with self._owner():
            if self._worker is None or not self._worker.is_alive():
                raise RuntimeError('no_lid_worker')
            trace = {} if trace is None else trace
            need(not trace,'stale_trace')
            begin = perf_counter()
            frames,cam = tuple(frames),dict(cam)
            paired_cold.check_window(frames,cam)
            scan = cold_extra.motion(frames)
            trace.update(motion_backend=scan.backend,motion=float(scan.score))
            need(0.<=scan.score<=1.,'moved_surface')
            checkpoint('motion')
            ev = burst_fast.evidence(frames,trace=trace)
            trace['evidence_ms'] = (perf_counter()-begin)*1000.
            checkpoint('evidence')
            floor_at = perf_counter()
            plane,info = ground.fit_slot(ev,0,cam,self.score)
            chart = native.Chart((info['normal'],info['height_mm']),cam)
            trace['full_floor_ms'] = (perf_counter()-floor_at)*1000.
            checkpoint('full_floor')

            def parent():
                proof_at = perf_counter()
                try:
                    halves = []
                    for slot in (1,2):
                        halves.append(ground.fit_slot(ev,slot,cam,self.score)[0])
                        checkpoint('floor_half')
                    proof = ground.agree(plane,info,halves,cam,scan.score)
                except measure.NUMERIC as exc:
                    return exc,None
                trace.update(floor=proof,floor_observed=True,source='measured_floor',
                             floor_ms=trace['full_floor_ms']+(perf_counter()-proof_at)*1000.)
                checkpoint('floor')
                answer = _wall(chart,ev,frames,self.kernels,checkpoint)
                checkpoint('sides')
                return None,answer

            proposal = self._exchange(chart,ev,parent,trace)
            checkpoint('proposal')
            phase = perf_counter()
            start = _confirm(chart,ev,frames,proposal,trace,checkpoint)
            trace['confirm_ms'] = (perf_counter()-phase)*1000.
            trace['ms'] = (perf_counter()-begin)*1000.
            return start
