"""Shared launch guard. Import before any array or vision library."""
import ctypes as ct
import os
from pathlib import Path
import sys


HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from printed_entry import _runtime


def room():
    if os.name != "nt" or ct.sizeof(ct.c_void_p) != 8:
        raise SystemExit("Win64 required by local memory guard")
    k = ct.WinDLL("kernel32", use_last_error=True)
    data = (ct.c_uint64*13)()
    if not k.K32GetPerformanceInfo(data, ct.sizeof(data)):
        raise ct.WinError(ct.get_last_error())
    free = data[5]*data[10]/1024**3
    commit = (data[2]-data[1])*data[10]/1024**3
    # The printed-entry geometry uses <90 MiB on this host. Keep a hard
    # 148 MiB job limit and at least ten times that in physical headroom.
    minimum = (1.9, 6.) if _runtime.guard is None else (1.6, 5.5)
    if free <= minimum[0] or commit <= minimum[1]:
        raise SystemExit(f"postpone: available {free:.3f} GiB, commit headroom {commit:.3f} GiB")
    if _runtime.guard is not None:
        _runtime.peak()


def restrict():
    room()
    _runtime.restrict()  # Single logical CPU, idle priority, 148 MiB Win64 Job, one OpenCV thread.
    room()


def peak():
    return _runtime.peak()
