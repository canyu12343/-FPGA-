"""One OSR3 discovery in flight. Only the main stream can release a model.

The existing controller verifies the physical burst before copying it into
an anonymous 17,203,200 byte slot. The solver has no camera, path argument
or publication channel. Only its inherited pipe can return a nomination.
A gap never lets a second job take ownership of a still occupied slot.
"""
from multiprocessing import get_context
from threading import Lock
from time import perf_counter
import zlib

import cv2
import numpy as np
from udp_contest_v9 import DTYPE

from ... import measure
from ...joint import current
from ...optics import native
from ...panels import need
from ...quality import scoped_motion as motion
from ...v19 import acquire, burst_fast, calibration_only
from ...v19.work_cut import Retired

SHAPE = (8, 480, 640)
BYTES = 8*480*640*DTYPE.itemsize


def _views(buffer):
    return np.frombuffer(buffer, DTYPE).reshape(SHAPE)


def _fingerprint(frames):
    return tuple(zlib.crc32(f) for f in frames)


def _guard(frames, expected):
    if frames.flags.writeable or len(expected) != 8 or _fingerprint(frames) != expected:
        raise RuntimeError("discovery_slot_changed")


def _solve(frames, rays, cam, trace, checkpoint, *, kernels=None, parallel=None):
    """Same nomination, independent halves, competition and motion vetoes."""
    from . import local
    first = acquire.cold(frames, cam, rays=rays, trace=trace, uprights=False,
                         temporal_guard=True, checkpoint=checkpoint, facet_slot=[], local=local,
                         nomination_math=kernels, parallel=parallel)
    checkpoint("nomination")
    final = acquire.reviewed(first, frames, "refine")
    local.certify(first, final)
    checkpoint("reviewed")
    trace["local_certified"] = True
    z = final.zones
    footprint = None if z is None else (z.maximum, z.retained, np.packbits(z.excluded))
    return final.proposal, footprint


def _child(pipe, buffer, stop, grid, parallel=None):
    cv2.setNumThreads(1)

    def checkpoint(stage):
        if stop.is_set():
            raise Retired(stage)

    try:
        rays = motion.Rays(grid)
        calibration_only.prepare(rays)
        need(native.connect(), "native_unavailable")
        burst_fast.connect()
        from . import cold_math
        kernels = cold_math.load()
        images = _views(buffer)
        images.flags.writeable = False
        pipe.send(("ready", rays.signature, BYTES))
        while True:
            item = pipe.recv()
            if item is None:
                return
            serial, check, cam = item
            start = perf_counter()
            _guard(images, check)
            trace = {}
            answer = None
            reason = ""
            try:
                checkpoint("slot")
                answer = _solve(tuple(images), rays, cam, trace, checkpoint, kernels=kernels,
                                parallel=parallel)
            except Retired:
                reason = "withdrawn"
            except measure.NUMERIC as exc:
                reason = str(exc)[:72] or "cold_rejected"
            _guard(images, check)
            trace["process_fit_ms"] = 1000.*(perf_counter()-start)
            pipe.send(("done", serial, check, trace, reason, answer))
            del answer, trace, item
    except (BrokenPipeError, EOFError):
        pass
    except Exception as exc:
        pipe.send(("fatal", type(exc).__name__, str(exc)[:80]))
    finally:
        if parallel is not None:
            parallel.close()
        pipe.close()


def _restore(raw, cam, trace, result, *, prepared=None):
    """Build a fresh tracker locally, on the receiver's immutable original."""
    need(trace.get("local_certified") is True and trace.get("floor_observed") is True
         and trace.get("refinement") == "refine", "missing_discovery_receipt")
    proposal, region = result
    zones = None
    if region is not None:
        maximum, retained, bits = region
        need(bits.size == 480*80 and bits.dtype == np.uint8, "invalid_exclusion")
        excluded = np.unpackbits(bits).reshape(SHAPE[1:]).view(bool)
        zones = motion.Zones(maximum, retained, excluded)
        zones.disjoint(proposal)
    need((trace["motion"] > 1.) == (zones is not None), "missing_exclusion")
    plane = trace["floor"]
    chart = native.Chart((plane["normal"], plane["height_mm"]), cam)
    ev = burst_fast.evidence(raw, zones) if prepared is None else prepared.consume(raw, zones)
    engine = current.Refit(chart, ev.eyes, *ev.observed, proposal)
    initial = acquire.Initial(chart, ev, proposal, engine, trace, zones)
    if prepared is not None and zones is not None:
        initial.prepared_light = prepared.light
    from .shared_refit import arm
    arm(initial)
    return initial


class Slot:
    """Owned by the station. Calls originate on its single executor."""
    def __init__(self, grid, *, parallel=False):
        self._busy = Lock()
        self._closed = False
        self._seq = 0
        ctx = get_context("spawn")
        self._buffer = ctx.RawArray("B", BYTES)
        self._pixels = _views(self._buffer)
        self._stop = ctx.Event()
        self._pipe, remote = ctx.Pipe()
        self._helpers = self._worker = None
        try:
            channel = None
            if parallel:
                from .parallel_nomination import Helpers
                self._helpers = Helpers(ctx, self._stop)
                channel = self._helpers.channel
            worker = ctx.Process(target=_child, args=(remote, self._buffer, self._stop, grid, channel),
                                 name="OSR3-cold", daemon=True)
            worker.start()
            self._worker = worker
            remote.close()
            if channel is not None:
                # The solver now owns the only open copies of these endpoints.
                channel.close()
            if not self._pipe.poll(12.):
                raise RuntimeError("discovery_start_timeout")
            reply = self._pipe.recv()
            if reply[0] != "ready" or reply[2] != BYTES:
                raise RuntimeError("discovery_start_failed", reply[:3])
            self.signature = reply[1]
            self.rim_identity = channel.rim_identity if channel is not None else None
        except BaseException:
            remote.close()
            self._abort()
            raise

    def _abort(self):
        # Reclaim only after confirming exit. Do not reuse a failed worker.
        if self._closed:
            return
        self._closed = True
        self._pipe.close()
        if self._worker is not None:
            if self._worker.is_alive():
                self._worker.terminate()
            self._worker.join()
            self._worker.close()
        if self._helpers is not None:
            self._helpers.close()
        self._pixels.view("u1").fill(0)
        self._pixels = self._buffer = None

    def close(self):
        with self._busy:
            if self._closed:
                return
            try:
                if self._worker.is_alive():
                    self._pipe.send(None)
                    self._worker.join(2.)
            except (BrokenPipeError, EOFError, OSError):
                pass
            finally:
                self._abort()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def _request(self, cam, check, checkpoint, prepared=None):
        self._seq += 1
        self._stop.clear()
        self._pipe.send((self._seq, check, cam))
        start = perf_counter()
        if prepared is not None:
            try:
                prepared.run(checkpoint)
            except Retired:
                # The receiver may have crossed a gap during the reduction.
                # Keep ownership and drain the outstanding reply as usual.
                self._stop.set()
        while not self._pipe.poll(.015):
            if not self._stop.is_set():
                try:
                    checkpoint("slot_fit")
                except Retired:
                    # Drain the response before reusing storage.
                    self._stop.set()
            if perf_counter()-start > 4. or not self._worker.is_alive():
                raise RuntimeError("discovery_unavailable")
        response = self._pipe.recv()
        if len(response) != 6 or response[:3] != ("done", self._seq, check):
            raise RuntimeError("discovery_protocol", response[1:3] if response[0] == "fatal" else "")
        return response[3:]

    def fit(self, raw, cam, rays, trace, checkpoint):
        need(type(rays) is motion.Rays and rays.signature == self.signature,
             "discovery_grid_mismatch")
        need(len(raw) == 8 and all(type(a) is np.ndarray and a.dtype == DTYPE and
             a.shape == SHAPE[1:] and a.flags.c_contiguous and not a.flags.writeable
             for a in raw), "read_only_burst")
        if not self._busy.acquire(blocking=False):
            raise RuntimeError("discovery_overlap")
        try:
            if self._closed:
                raise RuntimeError("discovery_closed")
            prepared = None
            if self._helpers is not None:
                from .prepare_burst import Prepare
                prepared = Prepare(raw, trace)
            checkpoint("slot_copy")
            begin = perf_counter()
            checks = _fingerprint(raw)
            for src, dst in zip(raw, self._pixels, strict=True):
                np.copyto(dst.view("u1"), src.view("u1"))
            trace["slot_copy_ms"] = 1000.*(perf_counter()-begin)
            checkpoint("slot_submit")
            try:
                begin = perf_counter()
                report, reason, result = self._request(cam, checks, checkpoint, prepared)
                trace["slot_wait_ms"] = 1000.*(perf_counter()-begin)
            except BaseException:
                self._abort()
                raise
        finally:
            if not self._closed:
                begin = perf_counter()
                self._pixels.view("u1").fill(0)
                trace["slot_clear_ms"] = 1000.*(perf_counter()-begin)
            self._busy.release()
        checkpoint("slot_return")
        if self._stop.is_set() or reason == "withdrawn":
            raise Retired("slot_fit")
        trace.update(report)
        if reason:
            raise ValueError(reason)
        t = perf_counter()
        if _fingerprint(raw) != checks:
            raise RuntimeError("discovery_source_changed")
        fitted = _restore(raw, cam, trace, result, prepared=prepared)
        trace["slot_restore_ms"] = 1000.*(perf_counter()-t)
        return fitted
