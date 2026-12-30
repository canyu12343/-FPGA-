"""Conservative, read-only admission for the optional Win64 experiment."""
import ctypes as ct
import os

import numpy as np


def unavailable(pairs):
    """Return a serial fallback reason. Never expand an affinity or a Job."""
    if os.name != "nt" or ct.sizeof(ct.c_void_p) != 8:
        return "platform"
    if any(os.environ.get(k) != "1" for k in
           ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS")):
        return "blas_threads"
    k = ct.WinDLL("kernel32", use_last_error=True)
    k.GetCurrentProcess.restype = ct.c_void_p
    p = ct.c_void_p(k.GetCurrentProcess())
    allowed, system = ct.c_size_t(), ct.c_size_t()
    if not k.GetProcessAffinityMask(p, ct.byref(allowed), ct.byref(system)):
        return "affinity_unknown"
    if allowed.value.bit_count() < 2:
        return "affinity"
    # Win64 PERFORMANCE_INFORMATION. Check machine headroom independently
    # of per-process quotas. Two dense tables may coexist with the full one.
    data = (ct.c_uint64 * 13)()
    if not k.K32GetPerformanceInfo(data, ct.sizeof(data)):
        return "memory_unknown"
    if data[5]*data[10] <= (5 << 29) or (data[2]-data[1])*data[10] <= (7 << 30):
        return "memory"
    member = ct.c_int()
    if not k.IsProcessInJob(p, None, ct.byref(member)):
        return "job_unknown"
    if member.value:
        # JOBOBJECT_EXTENDED_LIMIT_INFORMATION. The previous peaks give a
        # conservative lower bound on remaining private commit. Reserve for
        # the packed rows, indexing, residuals, temporary vectors and stack.
        info = (ct.c_uint64 * 18)()
        if not k.QueryInformationJobObject(None, 9, info, ct.sizeof(info), None):
            return "quota_unknown"
        reserve = (24 << 20) + 192 * np.count_nonzero(pairs)
        if ((info[2] & 0x100 and info[14]-info[16] < reserve) or
                (info[2] & 0x200 and info[15]-info[17] < reserve)):
            return "quota"
    return None
