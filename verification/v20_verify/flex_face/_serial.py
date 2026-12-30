"""Local single-process guard. Install it before importing numerical modules."""
import ctypes as ct
import os
from pathlib import Path
import site
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE.parent / "real_rim"), str(HERE.parent / "registration"),
                str(ROOT / "software/host_pc")]
import memory_guard as guard


def room(*, begin=False, synthetic=False):
    data = (ct.c_ulonglong*13)()
    if not guard.kernel.K32GetPerformanceInfo(data, ct.sizeof(data)):
        raise ct.WinError(ct.get_last_error())
    free = data[5]*data[10]/2**30
    commit = (data[2]-data[1])*data[10]/2**30
    floor = 1.3 if synthetic else 2.6 if begin else 1.8
    if free <= floor or commit <= (4. if synthetic else 7.):
        raise SystemExit(f"postpone_low_memory free_GiB={free:.3f} commit_GiB={commit:.3f}")
    return guard.peak()


def start(*, synthetic=False):
    if os.name != "nt" or ct.sizeof(ct.c_void_p) != 8 or not sys.dont_write_bytecode:
        raise SystemExit("Win64 and -B required")
    if sys.flags.no_user_site:
        sys.path.append(site.getusersitepackages())
    os.environ["NUMBA_NUM_THREADS"] = os.environ["OPENCV_FOR_THREADS_NUM"] = "1"
    guard.LIMIT = (158 if synthetic else 220)*guard.MiB
    k = guard.kernel = ct.WinDLL("kernel32", use_last_error=True)
    k.GetCurrentProcess.restype = k.CreateJobObjectW.restype = ct.c_void_p
    p = guard.this = ct.c_void_p(k.GetCurrentProcess())
    job = guard.job = ct.c_void_p(k.CreateJobObjectW(None, None))
    limits = guard._Job(flags=0x100, process_limit=guard.LIMIT)
    mask, total = ct.c_size_t(), ct.c_size_t()
    if (not job or ct.sizeof(limits) != 144
            or not k.SetInformationJobObject(job, 9, ct.byref(limits), ct.sizeof(limits))
            or not k.AssignProcessToJobObject(job, p)
            or not k.GetProcessAffinityMask(p, ct.byref(mask), ct.byref(total))
            or not k.SetProcessAffinityMask(p, ct.c_size_t(mask.value & -mask.value))
            or not k.SetPriorityClass(p, 0x40)):
        raise ct.WinError(ct.get_last_error())
    room(begin=True, synthetic=synthetic)
    import cv2
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    cv2.setRNGSeed(1703)
