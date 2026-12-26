"""Run a local numerical check on one Windows processor, without file caches."""
import ctypes
import os


def restrict():
    for key in ("OMP_NUM_THREADS", "OMP_THREAD_LIMIT", "OPENBLAS_NUM_THREADS",
                "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS", "OPENCV_FOR_THREADS_NUM"):
        os.environ[key] = "1"
    if os.name == "nt":
        api = ctypes.WinDLL("kernel32", use_last_error=True)
        process = ctypes.c_void_p(-1)
        allowed, system = ctypes.c_size_t(), ctypes.c_size_t()
        if not api.GetProcessAffinityMask(process, ctypes.byref(allowed), ctypes.byref(system)):
            raise ctypes.WinError(ctypes.get_last_error())
        index = allowed.value.bit_length()-1
        cpu = ctypes.c_size_t(1 << index)
        if not api.SetProcessAffinityMask(process, cpu):
            raise ctypes.WinError(ctypes.get_last_error())
        return index
    elif hasattr(os, "sched_getaffinity"):
        index = max(os.sched_getaffinity(0))
        os.sched_setaffinity(0, {index})
        return index
    raise RuntimeError("Cannot certify single-processor execution on this host")
