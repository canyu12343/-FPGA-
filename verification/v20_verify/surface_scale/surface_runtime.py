"""Original prediction resource budget, tighter admission for synthetic tests."""
import ctypes as ct
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
FLEX = HERE.parent/"flex_face"
sys.path.insert(0, str(FLEX))
import _serial as serial

sys.path.extend(str(HERE.parent/name) for name in ('background', 'floor_single'))

ROOT = serial.ROOT


def room(*, begin=False, synthetic=False):
    """Pause only at an observation boundary when other processes need room.

    Retain the original high-water and admission guards. Do not re-execute
    any observations, cross the synthetic boundary, or spin on a job error.
    """
    limit = time.monotonic()+120.
    waited = False
    while True:
        try:
            return serial.room(begin=begin, synthetic=synthetic)
        except SystemExit as exc:
            if (synthetic or begin or not str(exc).startswith("postpone_low_memory")
                    or time.monotonic() >= limit):
                raise
            # If even the lighter guard fails, release the process at once.
            serial.room(synthetic=True)
            if not waited:
                print("Pausing until the existing development memory guard passes", flush=True)
                waited = True
            time.sleep(2.)


def free_for_test():
    values = (ct.c_ulonglong*13)()
    k = ct.WinDLL("kernel32", use_last_error=True)
    if not k.K32GetPerformanceInfo(values, ct.sizeof(values)):
        raise ct.WinError(ct.get_last_error())
    free = values[5]*values[10]/2**30
    commit = (values[2]-values[1])*values[10]/2**30
    if free <= 2.5 or commit <= 7.:
        raise SystemExit(f"postpone_low_memory physical_GiB={free:.3f} commit_GiB={commit:.3f}")


def start(*, synthetic=False):
    if synthetic:
        free_for_test()
    serial.start(synthetic=synthetic)
    if synthetic:
        g = serial.guard
        g.LIMIT = 146*g.MiB
        new = g._Job(flags=0x100, process_limit=g.LIMIT)
        if not g.kernel.SetInformationJobObject(g.job, 9, ct.byref(new), ct.sizeof(new)):
            raise ct.WinError(ct.get_last_error())
        free_for_test()
        room(synthetic=True)
