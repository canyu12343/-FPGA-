"""Single-process budget for the two optional numerical verification drivers."""
import ctypes as ct
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE.parent), str(ROOT/"software/host_pc")]
guard = None


def room():
    if guard is not None:
        status = (ct.c_uint64*13)()
        if not guard.kernel.K32GetPerformanceInfo(status, ct.sizeof(status)):
            raise ct.WinError(ct.get_last_error())
        if status[5]*status[10] < 1.3*1024**3:
            raise SystemExit("postpone_low_ram")


def peak():
    return guard.peak() if guard is not None else {}


def restrict():
    """Called before NumPy by direct drivers, never during test discovery."""
    global guard
    import site
    for name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
                 "NUMBA_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        os.environ[name] = "1"
    if sys.flags.no_user_site:
        sys.path.append(site.getusersitepackages())
    if os.name != "nt":
        return
    sys.path.insert(0, str(HERE.parent/"real_rim"))
    import memory_guard as guard
    guard.LIMIT = 148*guard.MiB
    kernel = guard.kernel = ct.WinDLL("kernel32", use_last_error=True)
    room()
    kernel.GetCurrentProcess.restype = kernel.CreateJobObjectW.restype = ct.c_void_p
    proc = guard.this = ct.c_void_p(kernel.GetCurrentProcess())
    job = guard.job = ct.c_void_p(kernel.CreateJobObjectW(None, None))
    info = guard._Job(flags=0x200, job_limit=guard.LIMIT)
    mask, system = ct.c_size_t(), ct.c_size_t()
    if (not job or not kernel.SetInformationJobObject(job, 9, ct.byref(info), ct.sizeof(info))
            or not kernel.AssignProcessToJobObject(job, proc)
            or not kernel.GetProcessAffinityMask(proc, ct.byref(mask), ct.byref(system))
            or not kernel.SetProcessAffinityMask(proc, ct.c_size_t(mask.value & -mask.value))
            or not kernel.SetPriorityClass(proc, 0x40)):
        raise ct.WinError(ct.get_last_error())

    import cv2
    cv2.setNumThreads(1)
    room()
