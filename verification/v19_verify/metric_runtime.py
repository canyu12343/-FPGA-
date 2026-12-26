"""Limit standalone verification processes, never the live receiver."""
import ctypes
import os


def single_worker():
    for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        os.environ[name] = "1"
    if os.name == "nt":
        fn = ctypes.windll.kernel32
        proc = ctypes.c_void_p(fn.GetCurrentProcess())
        allowed = ctypes.c_size_t()
        system = ctypes.c_size_t()
        if not fn.GetProcessAffinityMask(proc, ctypes.byref(allowed), ctypes.byref(system)):
            raise RuntimeError("cannot query process affinity")
        core = 1 << (allowed.value.bit_length()-1)
        if not fn.SetProcessAffinityMask(proc, ctypes.c_size_t(core)):
            raise RuntimeError("cannot set single-core affinity")
    elif hasattr(os, "sched_setaffinity"):
        os.sched_setaffinity(0, {max(os.sched_getaffinity(0))})


def peak_mib():
    if os.name != "nt":
        return None
    class Counters(ctypes.Structure):
        _fields_ = [("size", ctypes.c_uint32), ("faults", ctypes.c_uint32),
                    ("peak", ctypes.c_size_t), ("tail", ctypes.c_size_t*7)]
    data = Counters()
    size = ctypes.sizeof(data)
    data.size = size
    proc = ctypes.c_void_p(ctypes.windll.kernel32.GetCurrentProcess())
    if not ctypes.windll.psapi.GetProcessMemoryInfo(proc, ctypes.byref(data), size):
        raise RuntimeError("process memory report unavailable")
    if data.peak > 1024**3:
        raise RuntimeError("verification memory limit exceeded")
    return round(data.peak/1024**2, 1)
