"""Concurrent search with a single decision owner, for the E99 slot only.

The helpers search the lid or the supplementary wall set of *one* verified
window. Only the solver can combine the ordered hypotheses, challenge a
competitor, inspect the eight original exposures and run the final review.
No helper can acquire a new frame or publish a box.
"""
from time import perf_counter
from types import SimpleNamespace
import os
import sys
import zlib

import cv2
import numpy as np

from ... import measure
from ...field_lab import solve
from ...optics import bootstrap, native
from ...v19 import cold_seed, track_seed
from ...v19.work_cut import Retired
from . import cold_math, fast_rim

SHAPE = (480, 640)
N = SHAPE[0]*SHAPE[1]
SIZE = N*5  # Q6, eligibility, two rectified gray planes
KINDS = ("rim", "lid")


def _planes(buffer):
    a = np.frombuffer(buffer, np.uint8, count=SIZE)
    return (a[:2*N].view("<u2").reshape(SHAPE), a[2*N:3*N].view(bool).reshape(SHAPE),
            *a[3*N:].reshape(2, *SHAPE))


def _check(buffer, tag):
    if len(tag) != 3 or zlib.crc32(buffer) != tag[1]:
        raise RuntimeError("nomination_evidence_changed")


def _compute(kind, chart, planes, kernels, use_native, check, *, rim=None):
    if rim is not None and (kind != "rim" or not use_native):
        raise RuntimeError("rim_native_wrong_scope")
    eyes = planes[2:]
    ev = SimpleNamespace(eyes=eyes, observed=planes[:2])
    nominee = cold_seed.prepare(chart, eyes)
    lid, sides = cold_seed.probes(nominee, grouped=True)
    if sides is None or (use_native and (kernels is None or not cold_math.attach(nominee, kernels))):
        raise RuntimeError("nomination_provider_mismatch")
    check("start")
    if kind == "lid":
        return solve.shot(lambda: bootstrap.lid(nominee, ev, probes=lid))
    q, valid = ev.observed
    if rim is not None:
        return rim.nominate(nominee, q, valid, eyes, kernels, check)
    columns = sides.accumulate(nominee, q, valid)
    rows = fast_rim.candidates(nominee, eyes, columns, checkpoint=check)
    return track_seed.fit_rows(nominee, q, valid, eyes, columns, rows, check)


def _requested_rim():
    # Helpers are created only for the E99 parallel slot. Neither serial
    # discovery nor the active tracker consults this environment variable.
    flag = os.getenv("PG200_RIM_NATIVE", "0")
    if flag == "0":
        return None
    if flag != "1":
        raise RuntimeError("invalid_PG200_RIM_NATIVE")
    from . import rim_native
    return rim_native.identity()


def _helper(pipe, kind, buffer, stop, rim_identity=None):
    def checkpoint(where):
        if stop.is_set():
            raise Retired(where)

    started = False
    try:
        cv2.setNumThreads(1)
        if not native.connect():
            raise RuntimeError("native_unavailable")
        kernels = cold_math.load()
        rim = None
        if rim_identity is not None:
            if kind != "rim":
                raise RuntimeError("rim_native_wrong_scope")
            from . import rim_native
            rim = rim_native.load()
            if rim.identity != rim_identity:
                raise RuntimeError("rim_native_start_mismatch")
        planes = _planes(buffer)
        for a in planes:
            a.flags.writeable = False
        pipe.send(("ready", kind) if rim is None else ("ready", kind, rim.identity))
        started = True
        previous = 0
        while True:
            request = pipe.recv()
            if request is None:
                return
            tag, chart = request
            if type(chart) is not native.Chart or tag[0] != previous+1:
                raise RuntimeError("nomination_job_order")
            previous = tag[0]
            _check(buffer, tag)
            start = perf_counter()
            status = "ok"
            try:
                result = _compute(kind, chart, planes, kernels, tag[2], checkpoint, rim=rim)
            except Retired:
                status, result = "retired", None
            except measure.NUMERIC as exc:
                status, result = "refuse", str(exc)[:100]
            _check(buffer, tag)
            pipe.send((kind, tag, status, result, (perf_counter()-start)*1000.))
            del result, chart, request
    except (EOFError, BrokenPipeError):
        pass
    except Exception as exc:
        if started or rim_identity is None:
            raise
        pipe.send(("failed", kind, str(exc)[:100]))
    finally:
        pipe.close()


def _reply(pipe, kind, tag):
    if not pipe.poll(3.):
        raise RuntimeError("nomination_timeout")
    packet = pipe.recv()
    if (type(packet) is not tuple or len(packet) != 5 or packet[:2] != (kind, tag)
            or packet[2] not in ("ok", "retired", "refuse")):
        raise RuntimeError("nomination_protocol")
    _, _, status, result, elapsed = packet
    if status == "ok" and type(result) is not (dict if kind == "lid" else list):
        raise RuntimeError("nomination_output")
    return status, result, elapsed


class Channel:
    """Used by one solver. Completion order must never decide the winner."""
    def __init__(self, pipes, buffer, *, rim_identity=None):
        self.pipes = tuple(pipes)
        self.buffer = buffer
        self.serial = 0
        self.rim_identity = rim_identity

    def close(self):
        for pipe in self.pipes:
            pipe.close()

    def search(self, chart, nominee, ev, frames, probes, options, checkpoint, trace):
        if type(chart) is not native.Chart or probes is None or "extra" not in options:
            raise RuntimeError("nomination_wrong_scope")
        if self.rim_identity is not None and trace.get("nomination_backend") != "native":
            raise RuntimeError("rim_native_provider_mismatch")
        begin = perf_counter()
        for dst, src in zip(_planes(self.buffer), (*ev.observed, *ev.eyes), strict=True):
            if dst.shape != src.shape or dst.dtype != src.dtype:
                raise RuntimeError("nomination_plane_format")
            np.copyto(dst, src, casting="no")
        self.serial += 1
        tag = self.serial, zlib.crc32(self.buffer), trace.get("nomination_backend") == "native"
        for pipe in self.pipes:
            pipe.send((tag, chart))
        trace["parallel_copy_ms"] = (perf_counter()-begin)*1000.
        replies = {}
        pending = set(KINDS)

        def receive(index):
            kind = KINDS[index]
            if kind not in replies:
                if kind not in pending:
                    raise RuntimeError("nomination_bad_response")
                pending.remove(kind)
                replies[kind] = _reply(self.pipes[index], kind, tag)
                trace["parallel_"+kind+"_ms"] = replies[kind][2]
                if kind == "rim" and self.rim_identity is not None and replies[kind][0] != "retired":
                    trace["rim_native_sha256"] = self.rim_identity[1]
                    trace["parallel_rim_native_ms"] = replies[kind][2]
            return replies[kind]

        def combine(primary):
            checkpoint("join_rim")
            status, more, _ = receive(0)
            if status == "retired":
                raise Retired("rim")
            if status == "refuse":
                raise ValueError(more)
            hits = primary + more
            return options["partition"](hits) if "partition" in options else hits

        try:
            sides = solve.shot(lambda: track_seed.pairs(
                nominee, ev, frames, probes=probes, checkpoint=checkpoint,
                partition=combine, full_face=options["full_face"]))
        finally:
            # A refusal or an early cut still owns the slab until both helpers
            # have stopped reading it. A broken pipe retires the whole slot.
            if len(pending)+len(replies) == len(KINDS):
                receive(0)
                state, lid, _ = receive(1)
                _check(self.buffer, tag)
                np.frombuffer(self.buffer, np.uint8).fill(0)
        if any(x[0] == "retired" for x in replies.values()):
            raise Retired("parallel")
        if state != "ok":
            raise ValueError(lid)
        trace["parallel_elapsed_ms"] = (perf_counter()-begin)*1000.
        checkpoint("lid")
        return lid, sides


class Helpers:
    """Parent-owned siblings, reaped even when the main discovery process fails."""
    def __init__(self, ctx, stop):
        rim_identity = _requested_rim()
        self.workers = []
        buffer = ctx.RawArray("B", SIZE)
        pipes = []
        try:
            for kind in KINDS:
                owner, remote = ctx.Pipe()
                pipes.append(owner)
                signature = rim_identity if kind == "rim" else None
                p = ctx.Process(target=_helper, args=(remote, kind, buffer, stop, signature),
                                name="OSR3-"+kind, daemon=True)
                try:
                    p.start()
                    self.workers.append(p)
                finally:
                    remote.close()
            for kind, pipe in zip(KINDS, pipes, strict=True):
                expected = ("ready", kind)
                if kind == "rim" and rim_identity is not None:
                    expected += (rim_identity,)
                reply = pipe.recv() if pipe.poll(10.) else None
                if reply != expected:
                    if kind == "rim" and rim_identity is not None:
                        raise RuntimeError("rim_native_start_failed", reply)
                    raise RuntimeError("nomination_start_failed")
        except BaseException:
            self.channel = Channel(pipes, buffer)
            self.close()
            raise
        self.channel = Channel(pipes, buffer, rim_identity=rim_identity)
        if rim_identity is not None and sys.stderr is not None:
            print("PG200_RIM_NATIVE_READY", *rim_identity, file=sys.stderr, flush=True)

    def close(self):
        if self.channel is None:
            return
        self.channel.close()
        for child in self.workers:
            child.join(.5)
            if child.is_alive():
                child.terminate()
                child.join()
            child.close()
        np.frombuffer(self.channel.buffer, np.uint8).fill(0)
        self.channel = None
        self.workers.clear()

    def __enter__(self):
        return self.channel

    def __exit__(self, *exc):
        self.close()
