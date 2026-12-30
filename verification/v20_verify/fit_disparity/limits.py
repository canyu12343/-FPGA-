"""Single-core, low-priority execution for the local numerical checks."""
import ctypes as ct
import os
from pathlib import Path
import site
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE.parent / "real_rim"), str(ROOT / "verification/v11_verify"),
                str(ROOT / "verification/sim_python")]
import memory_guard as guard

# A second, explicit mode for the 26 small arrays during desktop use.
# It uses a smaller OS-enforced job limit. No rendering or subprocesses.
COMPACT = os.environ.get("PG200_CORNERS_COMPACT") == "1"

def room(*, starting=False):
    info = (ct.c_ulonglong * 13)()
    if not guard.kernel.K32GetPerformanceInfo(info, ct.sizeof(info)):
        raise ct.WinError(ct.get_last_error())
    free = info[5] * info[10] / 2**30
    commit = (info[2] - info[1]) * info[10] / 2**30
    minimum = (1.7, 5.5) if COMPACT else (2.5, 7.)
    if free <= minimum[0] or commit <= minimum[1]:
        raise SystemExit(f"postpone_low_ram free_GiB={free:.3f} commit_GiB={commit:.3f}")
    return None if starting else guard.peak()


def start():
    if os.name != "nt" or not sys.dont_write_bytecode:
        raise SystemExit("Win64 -B required")
    os.environ["NUMBA_NUM_THREADS"] = os.environ["OPENCV_FOR_THREADS_NUM"] = "1"
    if sys.flags.no_user_site:
        sys.path.append(site.getusersitepackages())
    if COMPACT:
        # The preview test budget limits the whole job, not just this
        # process. Check both system margins before loading OpenCV.
        sys.path.insert(0, str(HERE.parent))
        from printed_entry import _runtime
        guard.kernel = ct.WinDLL("kernel32", use_last_error=True)
        room(starting=True)
        _runtime.restrict()
    else:
        guard.LIMIT = 174 * guard.MiB
        guard.restrict()
    proc, kernel = guard.this, guard.kernel
    mask, system = ct.c_size_t(), ct.c_size_t()
    if (not kernel.GetProcessAffinityMask(proc, ct.byref(mask), ct.byref(system))
            or not kernel.SetProcessAffinityMask(proc, ct.c_size_t(mask.value & -mask.value))
            or not kernel.SetPriorityClass(proc, 0x40)):
        raise ct.WinError(ct.get_last_error())
    room()
    import cv2
    cv2.ocl.setUseOpenCL(False)
    cv2.setNumThreads(1)
