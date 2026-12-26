"""Discrete event replay of measured TX grants against hardware FIFO writes."""
import argparse
from bisect import bisect_right
from collections import deque
import json
from pathlib import Path

import board19_arrivals as events
from board19_pins import check, sha, raw, create, run_path
from board19_packets import parse

HZ = 125_000_000
FRAME = 640*480


def boundaries(records, stride):
    accept = {r[0]: r[1] for r in records["OK"]}
    slots = [accept[i] if not i%FRAME else t for i,t,_ in records["WR"] if not i%stride]
    check(len(slots)*stride == 5*FRAME and all(a < b for a,b in zip(slots, slots[1:])), "slot timing")
    return slots


def schedule(slots, floor, period, hi=None, low=None):
    # WR m is the first TX edge strictly after commit. The synchronized
    # write pointer permits a registered start at m+3. A drain transition
    # needs one extra clock. In the reverse direction rp advances two
    # clocks before the earliest next packet, visible to drain 3 later.
    pending = deque(t+4 for t in slots)
    released = deque()
    grants = []
    fill, drain = 0, False
    never = 10**18
    if low is None and hi is not None:
        low = hi-2

    def event():
        return min(pending[0] if pending else never, released[0] if released else never)

    def update(limit):
        nonlocal fill, drain
        tick = event()
        while tick <= limit:
            if pending and pending[0] == tick:
                fill += 1
                pending.popleft()
            if released and released[0] == tick:
                fill -= 1
                released.popleft()
            if hi is not None:
                if fill >= hi:
                    drain = True
                elif fill <= low:
                    drain = False
            tick = event()

    last = -never
    for t in slots:
        start = max(t+3, last+floor)
        update(start)
        while start < last+period and not drain:
            start = min(last+period, event())
            update(start)
        grants.append(start)
        released.append(start+floor+1)
        last = start
    return grants


def burst(times, ns):
    ticks = round(HZ*ns/1e9)
    j = 0
    peak = 0
    for i,t in enumerate(times):
        while times[j] <= t-ticks:
            j += 1
        peak = max(peak, i-j+1)
    return peak


def score(records, stride, period, hi=None, low=None):
    slots = boundaries(records, stride)
    floor = {192:1125, 240:1381}[stride]
    grants = schedule(slots, floor, period, hi, low)
    if (stride,period,hi,low) == (192,1744,4,None):
        original = [r[0] for r in records["TX"]]
        if grants != original:
            i = next(i for i,(a,b) in enumerate(zip(original,grants,strict=True)) if a != b)
            raise AssertionError(f"TX grant #{i} was {original[i]}, expected {grants[i]}")
    gaps = sorted(b-a for a,b in zip(grants, grants[1:]))
    # Three full writer periods is a conservative Gray-pointer release
    # allowance. If this occupancy reaches 32, reject that pacer setting.
    freed = [t+floor-2+14 for t in grants]
    peak = max(i+1-bisect_right(freed,t) for i,t in enumerate(slots))
    n = FRAME//stride
    lags = [(grants[i]+floor-13-slots[i])/125 for i in range(n-1, len(slots), n)]
    return dict(stride=stride, period=period, high=hi, low=low, slots=len(slots), peak=peak,
                min_start_ticks=gaps[0], short=sum(t < period for t in gaps),
                burst_50us=burst(grants, 50000), burst_100us=burst(grants, 100000),
                burst_250us=burst(grants, 250000), burst_1ms=burst(grants, 1000000),
                max_age_us=max(lags), exact_legacy=(stride,period,hi,low) == (192,1744,4,None))


def profile(d):
    trace = events.inspect(d)
    records = parse(trace)
    runs = [(192,1744,4), (192,1744), (192,1680), (240,2180,4), (240,2160,26)]
    runs.extend((240,k) for k in range(1800, 2340, 20))
    results = [score(records, *row) for row in runs]
    return dict(trace=sha(trace), script=sha(raw(Path(__file__))), acceptance=results[0]["exact_legacy"],
                simulation=True, hardware=False, runs=results)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("--save", action="store_true")
    a = p.parse_args()
    d = run_path(a.run)
    result = profile(d)
    for t in result["runs"]:
        print(*(t[k] for k in ("stride", "period", "high", "peak", "min_start_ticks", "short",
                                 "burst_100us", "burst_1ms", "max_age_us")))
    if a.save:
        create(events.location(d)/"pacing.json", json.dumps(result, sort_keys=True, indent=2).encode())
