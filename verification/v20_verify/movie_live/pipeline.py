"""A single in-flight LIVE read alongside the existing session's decision.

The producer has no controller or history handle. Only the consumer can ask
the existing serialized history worker to unpack and verify a full frame.
"""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import os
import sys
from time import perf_counter, sleep


class Clock:
    """Wait on absolute perf_counter targets without a process-wide timer change."""
    def __enter__(self):
        self.handle = None
        self.name = "perf_counter_sleep"
        if os.name == "nt":
            import ctypes as ct
            k = ct.WinDLL("kernel32", use_last_error=True)
            ptr, word = ct.c_void_p, ct.c_uint32
            k.CreateWaitableTimerExW.argtypes = [ptr, ct.c_wchar_p, word, word]
            k.CreateWaitableTimerExW.restype = ptr
            k.SetWaitableTimer.argtypes = [ptr, ct.POINTER(ct.c_int64), ct.c_int32, ptr, ptr, ct.c_int]
            k.SetWaitableTimer.restype = ct.c_int
            k.WaitForSingleObject.argtypes = [ptr, word]
            k.WaitForSingleObject.restype = word
            k.CloseHandle.argtypes = [ptr]
            k.CloseHandle.restype = ct.c_int
            # CREATE_WAITABLE_TIMER_HIGH_RESOLUTION and just the rights to
            # arm and wait for this private timer. No timeBeginPeriod.
            self.handle = k.CreateWaitableTimerExW(None, None, 2, 0x100002)
            if not self.handle:
                raise ct.WinError(ct.get_last_error())
            self.name = "perf_counter_win32_high_resolution"
            self.ct, self.kernel = ct, k
        return self

    def until(self, due):
        while True:
            now = perf_counter()
            if now >= due:
                return now
            if self.handle is None:
                sleep(due-now)
            else:
                ct, k = self.ct, self.kernel
                delay = ct.c_int64(-max(1, int((due-now)*10_000_000)))
                if (not k.SetWaitableTimer(self.handle, ct.byref(delay), 0, None, None, False)
                        or k.WaitForSingleObject(self.handle, 1000) != 0):
                    raise RuntimeError("source_timer_failed")

    def __exit__(self, *exc):
        if self.handle and not self.kernel.CloseHandle(self.handle):
            raise self.ct.WinError(self.ct.get_last_error())


def _peak():
    """OS high-water marks, including preflight, session and native arrays."""
    if os.name == "nt":
        import psutil
        m = psutil.Process().memory_info()
        return dict(working_set_mib=m.peak_wset/2**20, committed_mib=m.peak_pagefile/2**20)
    import resource
    peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    return dict(working_set_mib=peak/(2**20 if sys.platform == "darwin" else 1024),
                committed_mib=None)


@dataclass
class Timing:
    seq: int
    due: float
    submitted: float
    started: float
    prepared: float
    arrived: float
    taken: float = 0.
    posted: float = 0.
    pending_history: int = 0


class Source:
    """One future total, including a completed but not yet consumed result."""
    def __init__(self, driver, prefix, decoder, timer, pool):
        self.driver, self.decoder, self.timer, self.pool = driver, decoder, timer, pool
        self.stream = iter(driver.stream(prefix))
        self.items = prefix.exposures
        self.next_seq = 1
        self.pending = None
        self.first_due = perf_counter()+driver.PERIOD

    def _read(self, seq, submitted, due):
        d = self.driver
        row = next(self.stream, None)
        d.ensure(row is not None, "short_pipeline_stream")
        start, item, data = row
        d.ensure(item is self.items[seq-1] and seq == item.seq, "wrong_pipeline_exposure")
        live, full = self.decoder(item, data, False, start)
        d.ensure(full is None and not live.full and live.seq == seq and item.live_crc == live.crc
                 and live.first_s == start and type(data) is bytes, "unexpected_pipeline_frame")
        if seq == len(self.items):
            # Exhaust the reader, including its trailing-byte check.
            d.ensure(next(self.stream, None) is None, "extra_pipeline_exposure")
        prepared = perf_counter()
        arrived = self.timer.until(due)
        d.ensure(submitted <= start <= prepared <= arrived and due <= arrived,
                 "early_pipeline_arrival")
        return (Timing(seq, due, submitted, start, prepared, arrived), item, data,
                d.replace(live, complete_s=arrived))

    def submit(self):
        seq = self.next_seq
        self.driver.ensure(self.pending is None and seq <= len(self.items), "pipeline_capacity")
        due = self.first_due+(seq-1)*self.driver.PERIOD
        self.pending = self.pool.submit(self._read, seq, perf_counter(), due)

    def take(self):
        self.driver.ensure(self.pending is not None, "no_pipeline_frame")
        stamp, item, data, live = self.pending.result()
        stamp.taken = perf_counter()
        self.driver.ensure(stamp.seq == self.next_seq and 0 <= stamp.taken-stamp.arrived < .120,
                           "expired_pipeline_frame")
        self.next_seq += 1
        self.pending = None
        return stamp, item, data, live


def _check_history(history, *, finish=False):
    """Surface a failed join even on a prefix ending before n+94."""
    pending = 0
    for result in history.frames:
        if result.done() or finish:
            result.result()
        else:
            pending += 1
    return pending


class Pipeline:
    def __init__(self, driver):
        self.driver = driver
        self.rows = []
        self.first_due = None

    def drive(self, bridge):
        d, tx = self.driver, bridge.history
        d.ensure(not self.rows and tx.worker is not None, "invalid_pipeline_state")
        count = len(bridge.prefix.exposures)
        with Clock() as clock:
            self.timer = clock.name
            source = None
            try:
                with ThreadPoolExecutor(1, "movie-live") as reader:
                    source = Source(d, bridge.prefix, bridge.decoder, clock, reader)
                    self.first_due = source.first_due
                    source.submit()
                    for seq in range(1, count+1):
                        tick, item, data, live = source.take()
                        _check_history(tx)
                        # Only NOW may the next exposure start preparation.
                        # The producer cannot ask for STILL or issue a decision.
                        if seq < count:
                            source.submit()
                        offset = tx.offset(seq)
                        full = None
                        if 0 <= offset < 8:
                            # FIFO puts unpack before History.checked. Its
                            # independent contract.live_crc still runs in full.
                            full = tx.worker.submit(d.still, live, item, data)
                        bridge.observe(tick.started, offset, live, full)
                        tick.pending_history = _check_history(tx)
                        tick.posted = perf_counter()
                        self.rows.append(tick)
                        del data, full, live
                    d.ensure(source.pending is None and len(self.rows) == count,
                             "incomplete_pipeline")
            finally:
                # Never close a generator while the producer is inside read().
                if source is not None and hasattr(source.stream, "close"):
                    source.stream.close()
        # A truncated request must not release. Still fail the run if any
        # submitted native/LIVE pair failed its independent check.
        _check_history(tx, finish=True)

    def report(self, times):
        d, rows = self.driver, self.rows
        d.ensure(len(times) == len(rows) > 0, "incomplete_pipeline_clock")
        for i, (r, (start, arrived, decided)) in enumerate(zip(rows, times, strict=True)):
            d.ensure(r.seq == i+1 and r.started == start and r.arrived == arrived
                     and r.due == self.first_due+i*d.PERIOD and r.due <= arrived
                     and r.submitted <= start <= r.prepared <= arrived <= r.taken <= decided <= r.posted
                     and (not i or (rows[i-1].taken <= r.submitted <= rows[i-1].posted <= r.taken)),
                     "pipeline_chronology")
        def stats(values):
            return d.np.percentile(d.np.asarray(values)*1000., [50, 95, 100]).tolist()
        def indices(condition):
            return [r.seq for r in rows if condition(r)]
        delays = [r.taken-r.due for r in rows]
        origin = self.first_due-d.PERIOD
        return dict(timer=self.timer, period_s=d.PERIOD, max_ahead=1,
                    peak_process=_peak(), future_frame_bytes=d.wire.COUNT*(d.wire.DTYPE.itemsize+5),
                    source_hz=len(rows)/(rows[-1].arrived-origin),
                    through_decision_hz=len(rows)/(times[-1][2]-origin),
                    max_pending_history=max(r.pending_history for r in rows),
                    late_preparations=indices(lambda r: r.prepared > r.due),
                    missed_arrivals=indices(lambda r: r.arrived >= r.due+d.PERIOD),
                    missed_decisions=indices(lambda r: times[r.seq-1][2] > r.due+d.PERIOD),
                    queued_behind_previous=indices(lambda r: r.seq > 1 and
                                                   r.arrived < rows[r.seq-2].posted),
                    max_periods_behind=int(max(delays)/d.PERIOD),
                    ms_p50_p95_max=dict(
                        worker_wait=stats([r.started-r.submitted for r in rows]),
                        read_sha_decode=stats([r.prepared-r.started for r in rows]),
                        source_wait=stats([r.arrived-r.prepared for r in rows]),
                        wake_lag=stats([r.arrived-max(r.due,r.prepared) for r in rows]),
                        arrival_lag=stats([r.arrived-r.due for r in rows]),
                        queue=stats([r.taken-r.arrived for r in rows]),
                        consumer=stats([t[2]-r.taken for r,t in zip(rows, times, strict=True)]),
                        scheduled_to_consume=stats(delays)),
                    first_due_after_start_ms=(self.first_due-rows[0].started)*1000.,
                    arrival_lag_ms=[(r.arrived-r.due)*1000. for r in rows],
                    preparation_ms=[(r.prepared-r.started)*1000. for r in rows],
                    queue_ms=[(r.taken-r.arrived)*1000. for r in rows])
