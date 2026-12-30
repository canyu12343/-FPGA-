"""Single-core Windows job for this small synthetic test. No shared settings."""
import ctypes as ct
import os

MIB = 1024**2
LIMIT = 171*MIB


class Job(ct.Structure):
    _fields_ = [("time", ct.c_int64*2), ("flags", ct.c_uint32),
                ("minimum", ct.c_size_t), ("maximum", ct.c_size_t),
                ("count", ct.c_uint32), ("affinity", ct.c_size_t),
                ("priority", ct.c_uint32), ("scheduling", ct.c_uint32),
                ("io", ct.c_uint64*6), ("process_limit", ct.c_size_t),
                ("job_limit", ct.c_size_t), ("peak_process", ct.c_size_t),
                ("peak_job", ct.c_size_t)]


def reserve():
    global kernel, process, job
    for key in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        os.environ[key] = "1"
    if os.name != "nt" or ct.sizeof(ct.c_void_p) != 8 or ct.sizeof(Job) != 144:
        raise SystemExit("Win64_required")
    k = kernel = ct.WinDLL("kernel32", use_last_error=True)
    k.GetCurrentProcess.restype = k.CreateJobObjectW.restype = ct.c_void_p
    process = ct.c_void_p(k.GetCurrentProcess())
    job = ct.c_void_p(k.CreateJobObjectW(None, None))
    info = Job(flags=0x300, process_limit=LIMIT, job_limit=LIMIT)
    mask, system = ct.c_size_t(), ct.c_size_t()
    if (not job or not k.SetInformationJobObject(job, 9, ct.byref(info), ct.sizeof(info))
            or not k.AssignProcessToJobObject(job, process)
            or not k.GetProcessAffinityMask(process, ct.byref(mask), ct.byref(system))
            or not k.SetProcessAffinityMask(process, ct.c_size_t(1 << (mask.value.bit_length()-1)))
            or not k.SetPriorityClass(process, 0x40)):
        raise ct.WinError(ct.get_last_error())
    check()


def check():
    info, data, proc = Job(), (ct.c_ulonglong*13)(), (ct.c_ulonglong*9)()
    proc[0] = ct.sizeof(proc)
    if (not kernel.K32GetPerformanceInfo(data, ct.sizeof(data))
            or not kernel.K32GetProcessMemoryInfo(process, proc, ct.sizeof(proc))
            or not kernel.QueryInformationJobObject(job, 9, ct.byref(info), ct.sizeof(info), None)):
        raise ct.WinError(ct.get_last_error())
    if data[5]*data[10] < 1.2*1024**3 or (data[2]-data[1])*data[10] < 7*1024**3:
        raise SystemExit("postpone_low_ram")
    if max(proc[1], info.peak_job) > LIMIT:
        raise MemoryError("budget exceeded")
    return dict(working_mib=round(proc[1]/MIB, 2), job_peak_mib=round(info.peak_job/MIB, 2))
