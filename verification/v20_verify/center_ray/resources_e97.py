"""Local-only benchmark resource limits. Call start before numerical imports."""
import ctypes as C
import os
from pathlib import Path
import site
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE.parent / folder)
                for folder in ("real_rim", "registration", "background")]
sys.path.insert(0, str(ROOT / "software/host_pc"))
import memory_guard as guard


def room(*, inside=False):
    data = (C.c_ulonglong * 13)()
    if not guard.kernel.K32GetPerformanceInfo(data, C.sizeof(data)):
        raise C.WinError(C.get_last_error())
    free = data[5] * data[10] / 2**30
    commit = (data[2] - data[1]) * data[10] / 2**30
    if free <= (1.8 if inside else 2.6) or commit <= 7.:
        raise SystemExit(f"postpone_low_memory free_GiB={free:.3f} commit_GiB={commit:.3f}")
    return guard.peak()


def start():
    if not sys.dont_write_bytecode or os.name != "nt":
        raise SystemExit("Win64_with_-B_required")
    os.environ["NUMBA_NUM_THREADS"] = os.environ["OPENCV_FOR_THREADS_NUM"] = "1"
    if sys.flags.no_user_site:
        sys.path.append(site.getusersitepackages())
    guard.LIMIT = 244 * guard.MiB
    guard.restrict()
    k, p = guard.kernel, guard.this
    mask, system = C.c_size_t(), C.c_size_t()
    if (not k.GetProcessAffinityMask(p, C.byref(mask), C.byref(system))
            or not k.SetProcessAffinityMask(p, C.c_size_t(mask.value & -mask.value))
            or not k.SetPriorityClass(p, 0x40)):
        raise C.WinError(C.get_last_error())
    room()
    import cv2
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    cv2.setRNGSeed(1703)
    room(inside=True)
