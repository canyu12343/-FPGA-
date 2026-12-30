"""One long-lived, local geometry interpreter off the LIVE tracking loop.

A single anonymous arena is shared by parent and spawned child only. The
parent records each request at the LIVE fence. Only a released, complete
burst and its three independent witnesses can enter the arena. No camera,
path, future image or movie handle is sent. All checks stay with EarlyBook.
"""

from copy import deepcopy
from dataclasses import replace
from multiprocessing import get_context
from threading import Lock
from time import perf_counter

import cv2
import psutil

from ..auto_pose.timeline import Request
from ..early_review import EarlyBook
from ..trackproof.contract import need
from . import arena


def _memory():
    mem = psutil.Process().memory_info()
    return dict(work_mib=round(getattr(mem, 'peak_wset', mem.rss) / 2**20, 2),
                commit_mib=round(getattr(mem, 'peak_pagefile', mem.vms) / 2**20, 2))


def _serve(pipe, buf, stop, factory, params, cores, foreground):
    """No untrusted pipes: both endpoints inherited from this parent."""
    try:
        cv2.setNumThreads(1)
        cv2.ocl.setUseOpenCL(False)
        proc = psutil.Process()
        proc.cpu_affinity(cores)
        if foreground:
            proc.nice(psutil.NORMAL_PRIORITY_CLASS)
        engine = factory()
        book = EarlyBook(**params, engine=engine, packed=True, parallel_identity=True,
                         fast_review=True)
        # A cut can arrive from the LIVE selector while the child is in
        # native code. A checkpoint on each side prevents a late receipt.
        book._withdrawn = stop
        engine.check = book._checkpoint
        pipe.send(('ready', dict(cores=proc.cpu_affinity(), priority=int(proc.nice()),
                                 threads=cv2.getNumThreads(), memory=_memory())))
        while True:
            op, token, payload = pipe.recv()
            if op == 'shutdown':
                book.cut('shutdown')
                return
            book._checkpoint()
            start = perf_counter()
            if op == 'add':
                fence, headers, marks, options = payload
                book.lock_window(*fence)
                burst, tail = arena.take(buf, headers)
                opened = perf_counter()
                try:
                    answer = book.add(burst, marks, tail, **options)
                finally:
                    del burst, tail
            elif op == 'solve':
                mode, options = payload
                opened = start
                answer = book.solve(mode, **options)
            else:
                raise ValueError('unknown_operation')
            book._checkpoint()
            message = dict(answer=answer, audit=book.timings(), memory=_memory(),
                           engine_log=engine.log, fit=engine.fit_log, frozen=engine.freeze_sha,
                           started_s=start, detached_s=opened, ready_s=perf_counter())
            need(message['memory']['work_mib'] < 390 and
                 message['memory']['commit_mib'] < 465, 'geometry_memory')
            pipe.send((op, token, message))
            del payload, answer, message
    except (EOFError, BrokenPipeError):
        pass
    except BaseException as exc:
        # Detail must not publish image data or partial results.
        try:
            pipe.send(('failed', type(exc).__name__, str(exc)[:120]))
        except (EOFError, OSError):
            pass
    finally:
        pipe.close()


class GeometryLane:
    """Parent endpoint. lock_window/cut do not wait for the numerical worker."""

    def __init__(self, factory, engine, params, *, cores, foreground):
        ctx = get_context('spawn')
        self.stop = ctx.Event()
        self.serial = Lock()
        self.guard = Lock()
        self.pending = []
        self.windows = []
        self.audit = {}
        self.engine = engine
        self.token = 0
        self.stats = []
        self.abort = None
        self.closed = False
        self.committed = 0
        self.buf = ctx.RawArray('B', arena.CAPACITY)
        self.pipe, other = ctx.Pipe()
        self.child = ctx.Process(target=_serve,
                                 args=(other, self.buf, self.stop, factory, params, cores,
                                       foreground), name='PG200-diagnostic-geometry', daemon=True)
        try:
            self.child.start()
            other.close()
            kind, *args = self._read(35.)
            need(kind == 'ready' and len(args) == 1 and args[0]['threads'] == 1,
                 'geometry_readiness')
            self.ready = args[0]
        except BaseException:
            other.close()
            self.close()
            raise

    def _read(self, timeout):
        try:
            need(self.pipe.poll(timeout), 'geometry_timeout')
            message = self.pipe.recv()
        except (EOFError, OSError) as exc:
            raise ValueError('geometry_disconnected') from exc
        if message[0] == 'failed':
            raise ValueError('geometry_child_' + str(message[-1])[:110])
        return message

    def lock_window(self, request, seq):
        with self.guard:
            need(not self.abort and not self.closed and type(request) is Request
                 and request.generation == len(self.windows) + 1 <= 3
                 and seq == request.first + 10, 'wrong_window')
            self.windows.append((request.first, request.record(seq)['stationary']))
            self.pending.append((replace(request), seq))

    def cut(self, reason):
        with self.guard:
            self.abort = self.abort or str(reason)[:96] or 'cut'
            self.stop.set()
            self.windows.clear()
            self.pending.clear()

    def _accept(self, op, data, begin):
        self.token += 1
        sent = perf_counter()
        try:
            self.pipe.send((op, self.token, data))
        except (EOFError, OSError) as exc:
            raise ValueError('geometry_send') from exc
        kind, tag, result = self._read(12.)
        now = perf_counter()
        with self.guard:
            need(not self.abort and not self.closed and not self.stop.is_set(), 'cancelled')
            need((kind, tag) == (op, self.token) and
                 begin <= sent <= result['started_s'] <= result['detached_s']
                 <= result['ready_s'] <= now, 'mixed_geometry_result')
            self.engine.fit_log = result['fit']
            self.engine.log = result['engine_log']
            self.engine.freeze_sha = result['frozen']
            self.audit = result['audit']
            self.stats.append(dict(op=op, ticket=tag, begin_s=begin, sent_s=sent,
                                   opened_s=result['started_s'], detached_s=result['detached_s'],
                                   ready_s=result['ready_s'], received_s=now, memory=result['memory']))
            return result['answer']

    def add(self, burst, marks, tail, **options):
        with self.serial:
            start = perf_counter()
            try:
                record = options['record']
                with self.guard:
                    need(not self.abort and not self.closed and self.pending
                         and self.committed + 1 == record['generation']
                         and record['released_s'] <= start, 'unreleased_history')
                    fence = self.pending.pop(0)
                    need(fence[0].first == record['first'], 'mismatched_first')
                headers = arena.put(self.buf, burst, tail)
                del burst, tail
                answer = self._accept('add', (fence, headers, marks, options), start)
                need(answer['stop'] == record['generation'], 'mismatched_visit')
                self.committed += 1
                return answer
            except BaseException:
                self.cut('geometry_add')
                raise

    def solve(self, mode, **options):
        with self.serial:
            begin = perf_counter()
            try:
                need(self.committed == 3 and not self.abort and not self.closed,
                     'three_released_stops')
                return self._accept('solve', (mode, options), begin)
            except BaseException:
                self.cut('geometry_solve')
                raise

    def timings(self):
        with self.guard:
            snapshot = deepcopy(self.audit)
        if self.committed == 3 and self.token == 4 and not self.abort:
            snapshot['process'] = self.record()
        return snapshot

    def record(self):
        with self.guard:
            need(not self.abort and self.committed == 3 and self.token == 4 and
                 [t['op'] for t in self.stats] == ['add'] * 3 + ['solve'], 'incomplete_lane')
            child = max(t['memory']['work_mib'] for t in self.stats)
            parent = _memory()
            return dict(begin=self.ready, transactions=deepcopy(self.stats),
                        buffer_bytes=arena.CAPACITY, parent=parent, worker_peak_mib=child,
                        peaks_sum_includes_shared_twice_mib=round(parent['work_mib'] + child, 2))

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.cut('shutdown')
        try:
            if self.child.pid is not None:
                if self.child.is_alive():
                    try:
                        self.pipe.send(('shutdown', 0, None))
                    except (EOFError, OSError):
                        pass
                self.child.join(3.)
                if self.child.is_alive():
                    self.child.terminate()
                    self.child.join(3.)
                need(not self.child.is_alive(), 'worker_shutdown_failed')
                self.child.close()
        finally:
            self.pipe.close()
            self.buf = None
