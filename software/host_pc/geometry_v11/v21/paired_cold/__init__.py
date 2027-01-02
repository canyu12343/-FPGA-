"""One stationary VGA search with an isolated lid helper and a single decision owner.

For an offline, already integrity-checked recording only. No transport, history,
tracking, label lookup, live publication or automatic switch from motion mode.
"""
from contextlib import contextmanager
from multiprocessing import get_context
from threading import Lock
from time import perf_counter
import zlib

import numpy as np
from udp_contest_v9 import DTYPE

from ... import measure
from ...field_lab import solve
from ...joint import current, inference
from ...optics import native, support
from ...panels import need
from ...quality import solid_evidence, visibility
from ...v19 import (acquire, burst_fast, cold_extra, cold_seed,
                    support_cold_fast, track_seed)
from ...v19.work_cut import uninterrupted
from ...v20.reentry import parallel_nomination as channel


def check_window(frames, cam):
    need(len(frames) == 8 and all(type(f) is np.ndarray and f.dtype == DTYPE
         and f.shape == channel.SHAPE and f.flags.c_contiguous
         and not f.flags.writeable for f in frames), 'read_only_burst')
    for eye in ('raw_left', 'raw_right'):
        need(len({zlib.crc32(f[eye].copy()) for f in frames}) == len(frames),
             'repeated_eye')
    need(set(cam) == set(measure.PARAMS)
         and np.isfinite([cam[k] for k in measure.PARAMS]).all()
         and min(cam['fx'], cam['fy'], cam['baseline_mm']) > 0., 'invalid_camera')


def reduce_ordered(lid, sides, trace):
    """Only a negative geometric result can be combined with a positive one."""
    for name, obs in (('lid', lid), ('sides', sides)):
        trace[name] = obs.get('reason', 'ok')
        trace[name+'_ms'] = obs['ms']
    proposal = inference.select(solve.combine(dict(reason='no_reference'), lid), sides)
    need('dims' in proposal, proposal.get('reason', 'missing_views'))
    return proposal


def confirm(chart, ev, frames, proposal, trace, checkpoint):
    engine = current.Refit(chart, ev.eyes, *ev.observed, proposal)
    acquire.half_check(trace, ev, engine)
    checkpoint('halves')
    visibility.check(frames, chart.cam, proposal)
    solid_evidence.check(proposal, chart.cam, ev.eyes, ev.observed, refit=engine)
    return acquire.Initial(chart, ev, proposal, engine, trace)


class Session:
    """Use one spawned worker for consecutive independent windows, never overlap jobs."""

    def __init__(self):
        self._guard = Lock()
        self._worker = self._pipe = self._buf = self._stop = None
        self._ticket = 0

    @contextmanager
    def _owner(self):
        if not self._guard.acquire(False):
            raise RuntimeError('busy_session')
        try:
            yield
        finally:
            self._guard.release()

    def __enter__(self):
        with self._owner():
            if self._worker is not None or not native.connect():
                raise RuntimeError('bad_nomination_session')
            ctx = get_context('spawn')
            self._stop = ctx.Event()
            self._buf = ctx.RawArray('B', channel.SIZE)
            self._pipe, child = ctx.Pipe()
            worker = ctx.Process(name='PG200-V21-lid', target=channel._helper,
                                 args=(child, 'lid', self._buf, self._stop), daemon=True)
            self._ticket = 0
            try:
                worker.start()
                self._worker = worker
                child.close()
                if not self._pipe.poll(10.) or self._pipe.recv() != ('ready', 'lid'):
                    raise RuntimeError('lid_helper_init')
            except BaseException:
                child.close()
                self._shutdown()
                raise
        return self

    def _wipe(self):
        if self._buf is not None:
            np.frombuffer(self._buf, np.uint8).fill(0)

    def _shutdown(self):
        worker = self._worker
        if worker is not None:
            self._stop.set()
            try:
                self._pipe.send(None)
            except (BrokenPipeError, EOFError, OSError):
                pass
            worker.join(1.)
            if worker.is_alive():
                worker.terminate()
                worker.join(2.)
                if worker.is_alive():
                    raise RuntimeError('lid_worker_not_reaped')
            worker.close()
        if self._pipe is not None:
            self._pipe.close()
        self._wipe()
        self._worker = self._pipe = self._buf = self._stop = None

    def __exit__(self, *exc):
        with self._owner():
            self._shutdown()

    def _search(self, chart, ev, frames, side, trace, checkpoint):
        start = perf_counter()
        # The child never sees the recording, the exposure sequence, or the
        # candidate chosen by the other branch. Reply order has no authority.
        try:
            for dst, src in zip(channel._planes(self._buf), (*ev.observed, *ev.eyes), strict=True):
                if src.shape != dst.shape or src.dtype != dst.dtype:
                    raise RuntimeError('unexpected_plane')
                np.copyto(dst, src, casting='no')
            self._ticket += 1
            tag = (self._ticket, zlib.crc32(self._buf), False)
            self._pipe.send((tag, chart))
            sides = solve.shot(side)
            checkpoint('sides')
            status, lid, child_ms = channel._reply(self._pipe, 'lid', tag)
            channel._check(self._buf, tag)
            if status != 'ok':
                raise RuntimeError('lid_helper_'+status)
            trace['worker_ms'] = child_ms
        except BaseException:
            # Never reuse the slot after a cut, partial send or stale reply.
            self._shutdown()
            raise
        self._wipe()
        trace['joint_ms'] = (perf_counter()-start)*1000.
        checkpoint('lid')
        return reduce_ordered(lid, sides, trace)

    def cold(self, frames, cam, *, trace=None, checkpoint=uninterrupted):
        """Return a provisional seed. The caller must still run acquire.reviewed."""
        with self._owner():
            if self._worker is None or not self._worker.is_alive():
                raise RuntimeError('no_lid_worker')
            trace = {} if trace is None else trace
            need(not trace, 'stale_trace')
            frames = tuple(frames)
            cam = dict(cam)
            check_window(frames, cam)
            start = perf_counter()
            scan = cold_extra.motion(frames)
            trace.update(motion_backend=scan.backend, motion=float(scan.score))
            need(scan.score <= 1., 'moved_surface')
            checkpoint('motion')
            ev = burst_fast.evidence(frames, trace=trace)
            trace['evidence_ms'] = 1000.*(perf_counter()-start)
            checkpoint('evidence')
            chart, plane = support.fit(ev, cam, scan.score, numeric=support_cold_fast)
            trace.update(floor=plane, floor_observed=True, source='measured_floor')
            trace['floor_ms'] = 1000.*(perf_counter()-start)-trace['evidence_ms']
            checkpoint('floor')
            nominee = cold_seed.prepare(chart, ev.eyes)
            _, sides = cold_seed.probes(nominee, grouped=True)
            if sides is None or type(chart) is not native.Chart:
                raise RuntimeError('no_nomination_backend')

            def side():
                return track_seed.pairs(nominee, ev, frames, probes=sides,
                                        checkpoint=checkpoint)

            proposal = self._search(chart, ev, frames, side, trace, checkpoint)
            checkpoint('proposal')
            result = confirm(chart, ev, frames, proposal, trace, checkpoint)
            trace['ms'] = (perf_counter()-start)*1000.
            return result
