"""Strict one-core guard, installed before importing NumPy/OpenCV."""
import ctypes as ct
import os
from rim_accelerate import budget


def check(*, start=False):
    if os.name != "nt":
        raise SystemExit("Win64_required")
    k = ct.WinDLL("kernel32", use_last_error=True)
    info = (ct.c_ulonglong*13)()
    if not k.K32GetPerformanceInfo(info, ct.sizeof(info)):
        raise ct.WinError(ct.get_last_error())
    physical = info[5]*info[10]/1024**3
    commit = (info[2]-info[1])*info[10]/1024**3
    if physical <= 2.5 or commit <= 7.:
        raise SystemExit("paused physical=%.3f GiB commit=%.3f GiB" % (physical, commit))
    if not start:
        return budget.check()


def reserve():
    check(start=True)
    budget.LIMIT = min(budget.LIMIT, 165*budget.MIB)
    budget.reserve()
    check()


def clock():
    k = budget.kernel
    k.GetCurrentThread.restype = ct.c_void_p
    thread = ct.c_void_p(k.GetCurrentThread())
    cycles = ct.c_ulonglong()

    def read():
        if not k.QueryThreadCycleTime(thread, ct.byref(cycles)):
            raise ct.WinError(ct.get_last_error())
        return cycles.value
    return read
