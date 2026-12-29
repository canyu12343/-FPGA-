"""Read-only counter sampling for a dedicated link, no addresses or camera data.

Never count driver drops while no program is listening. Compare differences
between *interior* snapshots of the same view only, and report the shorter
interval. Counters can include unrelated local discovery traffic; frame IDs,
on-chip timestamps and checksums remain authoritative.
"""
import builtins
from functools import lru_cache
import os
import math
from statistics import median
from threading import Event, Thread
import time

from dev_roll import require, read, save
from dev_pixels import RESULTS, sha


PERIOD = .25
# Win32 ERROR_BUFFER_OVERFLOW / ERROR_INSUFFICIENT_BUFFER / ERROR_MORE_DATA.
# An errno of the same number, or any failure outside enumeration, is unrelated.
BUFFER_ERRORS = (111, 122, 234)


def _reason(stage, exc=None):
    # Never include exception text, args, names, addresses or adapter identifiers.
    reason = dict(stage=stage)
    if exc is not None:
        cls = type(exc)
        reason["error"] = cls.__name__ if getattr(builtins, cls.__name__, None) is cls else "OtherError"
        if isinstance(exc, OSError):
            for key in ("winerror", "errno"):
                code = getattr(exc, key, None)
                if type(code) is int and 0 < code <= 65535:
                    reason[key] = code
    return reason


class _Fault(Exception):
    def __init__(self, stage, exc=None):
        super().__init__(stage)
        self.reason = _reason(stage, exc)


@lru_cache(maxsize=1)
def _identity_reader():
    if os.name != "nt":
        from socket import if_nametoindex
        return if_nametoindex
    import ctypes as ct
    api = ct.WinDLL("iphlpapi", winmode=0x800)
    luid, guid = ct.c_uint64, ct.c_ubyte * 16
    resolve, identify = api.ConvertInterfaceAliasToLuid, api.ConvertInterfaceLuidToGuid
    resolve.argtypes, resolve.restype = [ct.c_wchar_p, ct.POINTER(luid)], ct.c_uint32
    identify.argtypes, identify.restype = [ct.POINTER(luid), ct.POINTER(guid)], ct.c_uint32

    def identity(name):
        token, stable = luid(), guid()
        code = resolve(name, ct.byref(token)) or identify(ct.byref(token), ct.byref(stable))
        if code:
            raise ct.WinError(code)
        if not token.value or not any(stable):
            raise _Fault("invalid_identity")
        return token.value, bytes(stable)

    return identity


def counter(name):
    import psutil
    try:
        cards = psutil.net_io_counters(pernic=True, nowrap=False)
    except Exception as exc:
        raise _Fault("enumeration", exc) from None
    if name not in cards:
        raise _Fault("adapter_missing", KeyError())
    row = cards[name]
    # The CPU sample is from this thread only; skip its first interval below.
    # No per-process inspection, adapter changes or administrator privileges.
    try:
        cpu = psutil.cpu_percent(interval=None)
    except Exception as exc:
        raise _Fault("cpu", exc) from None
    try:
        memory = psutil.virtual_memory().available
    except Exception as exc:
        raise _Fault("memory", exc) from None
    return [row.bytes_recv, row.packets_recv, row.dropin, row.errin, cpu, memory]


def _valid(row, size):
    return (len(row) == size and size in (6, 8)
            and all(type(t) in (int, float) and math.isfinite(t) for t in row[:2])
            and row[0] <= row[1] and all(type(v) is int and v >= 0 for v in row[2:6])
            and (size == 6 or (type(row[6]) in (int, float) and 0 <= row[6] <= 100
                               and type(row[7]) is int and row[7] >= 0)))


class Watch:
    def __init__(self, read_card=counter, *, identify=None):
        self.samples = []
        self.stop = Event()
        self.failed = False
        self.failure = None
        self.retries = []
        self.pending = None
        self.checked = False
        self.read_card = read_card
        self.identify = identify
        self.stage = "startup"

    def _check(self, name, identity):
        self.stage = "identity"
        if os.environ.get("PG200_ADAPTER") != name:
            raise _Fault("selection_changed")
        current = self.identify(name)
        if not current or (identity is not None and current != identity):
            raise _Fault("identity_changed")
        return current

    def _sample(self, name, identity):
        begin = time.perf_counter()
        for attempt in range(2):
            identity = self._check(name, identity)
            if attempt:
                if self.stop.is_set() or time.perf_counter() - begin >= PERIOD:
                    raise _Fault("retry_expired")
                self.retries.append(dict(sample=len(self.samples)+1, **self.pending))
            self.stage = "read"
            try:
                values = self.read_card(name)
                break
            except _Fault as exc:
                first = exc.reason
                if (attempt or first["stage"] != "enumeration" or first.get("error") != "OSError"
                        or first.get("winerror") not in BUFFER_ERRORS):
                    raise
                self.pending = first
        self._check(name, identity)
        # Bracket both attempts, so an interior window never gains a partly
        # observed interval. A late re-read cannot qualify as a fresh sample.
        end = time.perf_counter()
        if attempt and end - begin >= PERIOD:
            raise _Fault("retry_overrun")
        self.stage = "validation"
        row = [begin, end, *values]
        if not _valid(row, len(self.samples[0]) if self.samples else 8):
            raise _Fault("invalid_sample")
        if self.samples:
            prior = self.samples[-1]
            if prior[1] > begin:
                raise _Fault("clock_order")
            if any(x > y for x, y in zip(prior[2:6], row[2:6])):
                raise _Fault("counter_reset")
        self.samples.append(row)
        self.pending = None
        return identity

    def _loop(self):
        try:
            self.stage = "configuration"
            name = os.environ["PG200_ADAPTER"]
            if not name:
                raise _Fault("empty_selection")
            self.stage = "identity_setup"
            if self.identify is None:
                self.identify = _identity_reader()
            identity = None
            while not self.stop.is_set():
                identity = self._sample(name, identity)
                self.stage = "wait"
                self.stop.wait(PERIOD)
        except BaseException as exc:
            # A worker failure must never pass after three earlier good rows.
            self.failed = True
            reason = exc.reason if isinstance(exc, _Fault) else _reason(self.stage, exc)
            self.failure = dict(sample=len(self.samples)+1, **reason)

    def __enter__(self):
        self.worker = Thread(target=self._loop, daemon=True, name="NIC statistics")
        self.worker.start()
        return self

    def __exit__(self, *exc):
        self.stop.set()
        self.worker.join(2.)
        if self.worker.is_alive():
            self.failure = dict(sample=len(self.samples)+1, stage="join_timeout", during=self.stage)
        elif not self.failure and (self.failed or len(self.samples) <= 2):
            self.failure = dict(sample=len(self.samples)+1, stage="insufficient_samples")
        if self.failure:
            self.failed = True
            if self.pending:
                self.failure.update(first_error=self.pending["error"], first_winerror=self.pending["winerror"])
            details = " ".join(f"{k}={v}" for k, v in self.failure.items())
            message = (f"no reliable NIC samples: {details} completed={len(self.samples)}"
                       f" retries={len(self.retries)}")
            if not exc[0]:
                raise ValueError(message)
            if hasattr(exc[1], "add_note"):
                exc[1].add_note(message)
            else:
                import sys
                print(message, file=sys.stderr, flush=True)
        self.checked = not exc[0] and not self.failed

    def seal(self, station, browser, processors=None):
        require(self.checked and not self.failed, "NIC sampling not validated")
        result = dict(station=station, browser=browser, samples=self.samples,
                      retry_count=len(self.retries), retries=self.retries,
                      start=sha(RESULTS/station/"start.json"), image_data=False)
        if processors is not None:
            result["processors"] = processors
        return save("wire", result)


def inside(samples, a, b, received):
    size = len(samples[0]) if samples else 0
    require(size in (6,8) and all(_valid(s,size) for s in samples)
            and all(x[1]<=y[0] for x,y in zip(samples,samples[1:])),
            "counter sampling order")
    rows = [s for s in samples if s[0] >= a and s[1] < b]
    require(len(rows)>=2 and all(min(v-u for u,v in zip(x[2:6],y[2:6]))>=0
            for x,y in zip(rows,rows[1:])), "insufficient or reset counters")
    left, right = rows[0], rows[-1]
    t0, t1 = .5*(left[0]+left[1]), .5*(right[0]+right[1])
    received_bytes, packets, discards, errors = [x-y for x,y in zip(right[2:6], left[2:6])]
    load = {}
    if size==8:
        load = dict(cpu_busy_median_pct=round(median(s[6] for s in rows[1:]),1),
                    available_min_mib=min(s[7] for s in rows)//1048576)
    complete = sum(t0 <= row[0] < t1 for row in received)
    return dict(seconds=round(t1-t0,5), max_sample_ms=round(1000.*max(s[1]-s[0] for s in rows),3),
                bytes_received=received_bytes, packets_received=packets, driver_discards=discards,
                receive_errors=errors, complete=complete,
                intervals=len(rows)-1, intervals_with_discards=sum(y[4]>x[4] for x,y in zip(rows,rows[1:])),
                excluded_s=round((b-a)-(t1-t0),5), **load)


def load(name, station, browser):
    values = read(name)
    require(values["station"] == station and values["browser"] == browser and
            values["start"] == sha(RESULTS/station/"start.json") and not values["image_data"],
            "counter session mismatch")
    rows = values["samples"]
    if "retry_count" in values or "retries" in values:
        events = values.get("retries")
        require(isinstance(events, list) and type(values.get("retry_count")) is int
                and values["retry_count"] == len(events), "counter retry count")
        last = 0
        for event in events:
            require(isinstance(event, dict) and type(event.get("sample")) is int
                    and last < event["sample"] <= len(rows)
                    and event.get("stage") == "enumeration" and event.get("error") == "OSError"
                    and type(event.get("winerror")) is int and event["winerror"] in BUFFER_ERRORS,
                    "counter retry evidence")
            last = event["sample"]
            sample = rows[last-1]
            require(_valid(sample, 8) and sample[1]-sample[0] < PERIOD, "late counter retry")
    return rows
