"""Small single-core profile of the production proposal and measurement.

Instrumentation is installed only in this process and restored on exit. No
hardware, model weights, private frames or timing claims about a real camera.
"""
from collections import defaultdict
from contextlib import ExitStack
import ctypes
from functools import wraps
from inspect import getattr_static
import os
from time import perf_counter_ns, thread_time_ns
from unittest.mock import patch

if __name__ == "__main__":
    from track_limits import restrict
    cpu = restrict()

from dev_roll import np
from test_track_motion import Inputs, arm, verify, check_pose, Scene
from geometry_v11 import measure
from geometry_v11.joint import current
from geometry_v11.v19 import (acquire, session, track_session as track, track_rigid as rigid,
                              track_remeasure as fit, tracked_fit, lock)


if os.name == "nt":
    query = ctypes.WinDLL("kernel32", use_last_error=True).QueryThreadCycleTime
    handle = ctypes.c_void_p(-2)
    cycles = ctypes.c_uint64()

    def active():
        if not query(handle, ctypes.byref(cycles)):
            raise ctypes.WinError(ctypes.get_last_error())
        return cycles.value
else:
    active = thread_time_ns


def timer(owner, name, times):
    target = getattr(owner, name)
    label = target.__qualname__

    @wraps(target)
    def invoke(*args, **kwargs):
        begin = perf_counter_ns()
        cost = active()
        try:
            return target(*args, **kwargs)
        finally:
            times["_"+label] += active()-cost
            times[label] += perf_counter_ns()-begin

    fn = staticmethod(invoke) if isinstance(getattr_static(owner, name), staticmethod) else invoke
    return patch.object(owner, name, fn)


def monitoring(stack, times):
    targets = ((session.Automatic, ("_check", "update")), (acquire, ("eye_keys",)),
               (measure, ("geometry", "check_signal")),
               (track.Follow, ("challenge", "project", "preview")),
               (rigid.Register, ("propose", "estimate", "follow", "coverage")),
               (fit.Measure, ("check", "prepare", "strokes", "interior")),
               (fit, ("witness_fold",)), (fit.Photometry, ("verify",)),
               (current.Stroke, ("measure",)), (current.Patches, ("measure",)),
               (tracked_fit.Differential, ("step",)), (lock.Lock, ("update",)))
    for kind, names in targets:
        for name in names:
            stack.enter_context(timer(kind, name, times))


def stream(src):
    for idx in range(8):
        yield "initial", src.emit(src.fixed)
    for idx in range(1, 17):
        view = Scene(yaw=34.+.4*idx).render(3.*idx, 1.5*idx)
        yield ("short" if idx <= 3 else "moving"), src.emit(view)
    for idx in range(12):
        yield ("settle" if idx < 3 else "parked"), src.emit(view)


def profile():
    src = Inputs(42)
    ledger = defaultdict(list)
    times = defaultdict(int)
    with ExitStack() as stack:
        driver, (ctrl,) = arm(src, stack, False)
        monitoring(stack, times)
        for k, (phase, raw) in enumerate(stream(src), 11):
            times.clear()
            begin = perf_counter_ns()
            args = driver.emit(raw, k)
            times["receive"] = perf_counter_ns()-begin
            result = ctrl.update(*args)
            if phase in ("moving", "short"):
                if not check_pose(result, args):
                    raise AssertionError(result)
            elif phase != "settle":
                verify(result, args, ("live",))
            ledger[phase].append(dict(times))
    for phase in ("initial", "moving", "parked"):
        rows = ledger[phase]
        print(phase, len(rows), "median and p90 wall ms, active share %, inclusive")
        values = {}
        total = sum(r["_Automatic.update"] for r in rows)
        for key in {k for r in rows for k in r if not k.startswith("_")}:
            q = np.percentile([r.get(key, 0) for r in rows], [50, 90])/1.e6
            share = sum(r.get("_"+key, 0) for r in rows)/total
            values[key] = (*np.round(q, 3), round(100.*share, 2))
        print(sorted(values.items(), key=lambda item: -item[1][-1]))


if __name__ == "__main__":
    print("Single logical CPU", cpu)
    profile()
