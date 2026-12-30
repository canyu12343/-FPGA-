"""Fail closed before importing NumPy, codecs or opening the two temporary files."""
import ctypes as ct
import os
from pathlib import Path
import sys
from time import monotonic


HERE = Path(__file__).resolve().parent
MIB = 1 << 20
COMMIT, RESIDENT = 160, 112
_job = None


def need(ok, reason):
    if not ok:
        raise ValueError(reason)


def restrict():
    global _job, _k, _proc, _thread, _mask, _until
    need(sys.platform == "win32" and ct.sizeof(ct.c_void_p) == 8, "requires_win64")
    need(sys.flags.no_user_site and sys.dont_write_bytecode, "use_python_-s_-B")
    need(_job is None and not {"numpy", "cv2", "scipy", "zstandard"} & sys.modules.keys(),
         "fresh_process_required")
    for key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
                "NUMEXPR_NUM_THREADS", "BLIS_NUM_THREADS"):
        os.environ[key] = "1"
    _k = ct.WinDLL("kernel32", use_last_error=True)
    _k.GetCurrentProcess.restype = _k.GetCurrentThread.restype = ct.c_void_p
    _k.CreateJobObjectW.restype = ct.c_void_p
    _proc, _thread = ct.c_void_p(_k.GetCurrentProcess()), ct.c_void_p(_k.GetCurrentThread())
    _job = ct.c_void_p(_k.CreateJobObjectW(None, None))
    # Win64 JOBOBJECT_EXTENDED_LIMIT_INFORMATION, one process, hard private commit.
    info = (ct.c_uint64 * 18)()
    info[2], info[5], info[14] = 0x108, 1, COMMIT * MIB
    allowed, system = ct.c_size_t(), ct.c_size_t()
    if (not _job or not _k.SetInformationJobObject(_job, 9, info, ct.sizeof(info))
            or not _k.AssignProcessToJobObject(_job, _proc)
            or not _k.SetProcessWorkingSetSizeEx(_proc, ct.c_size_t(MIB),
                                                ct.c_size_t(RESIDENT * MIB), 4)
            or not _k.GetProcessAffinityMask(_proc, ct.byref(allowed), ct.byref(system))):
        raise ct.WinError(ct.get_last_error())
    _mask = allowed.value & -allowed.value
    if (not _mask or not _k.SetProcessAffinityMask(_proc, ct.c_size_t(_mask))
            or not _k.SetPriorityClass(_proc, 0x40)):
        raise ct.WinError(ct.get_last_error())
    _until = monotonic() + 60.
    return check(start=True)


def cycles():
    value = ct.c_ulonglong()
    if not _k.QueryThreadCycleTime(_thread, ct.byref(value)):
        raise ct.WinError(ct.get_last_error())
    return value.value


def check(*, start=False):
    need(_job and monotonic() < _until, "not_bounded_or_timeout")
    need(not {"cv2", "scipy", "movie_reader", "bridge"} & sys.modules.keys(), "heavy_import")
    info, mem = (ct.c_uint64 * 13)(), (ct.c_uint64 * 9)()
    mem[0] = ct.sizeof(mem)
    allowed, system = ct.c_size_t(), ct.c_size_t()
    if (not _k.K32GetPerformanceInfo(info, ct.sizeof(info))
            or not _k.K32GetProcessMemoryInfo(_proc, mem, ct.sizeof(mem))
            or not _k.GetProcessAffinityMask(_proc, ct.byref(allowed), ct.byref(system))):
        raise ct.WinError(ct.get_last_error())
    need(allowed.value == _mask and _k.GetPriorityClass(_proc) == 0x40, "lost_binding")
    free = info[5] * info[10] // MIB
    head = (info[2] - info[1]) * info[10] // MIB
    need(free >= (768 if start else 576) and head >= (1536 if start else 1024),
         "insufficient_memory")
    need(mem[1] <= RESIDENT * MIB and mem[8] <= COMMIT * MIB, "peak_memory")
    return dict(cpu=_mask.bit_length() - 1, priority="idle", free_mib=free, headroom_mib=head,
                peak_work_mib=round(mem[1] / MIB, 2), peak_commit_mib=round(mem[8] / MIB, 2))
