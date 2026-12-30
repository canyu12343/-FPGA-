"""Bound this Win64 CLI process before reading either permitted scalar receipt."""
import ctypes as ct
import sys

MIB = 1 << 20
_job = None


def require(ok, why):
    if not ok:
        raise ValueError(why)


def restrict():
    global _job, _k, _self
    require(sys.dont_write_bytecode and sys.flags.no_site, "use_python_-S_-B")
    require(sys.platform == "win32" and ct.sizeof(ct.c_void_p) == 8, "requires_win64")
    require(_job is None, "already_restricted")
    _k = ct.WinDLL("kernel32", use_last_error=True)
    _k.GetCurrentProcess.restype = _k.CreateJobObjectW.restype = ct.c_void_p
    _self = ct.c_void_p(_k.GetCurrentProcess())
    _job = ct.c_void_p(_k.CreateJobObjectW(None, None))
    # Win64 JOBOBJECT_EXTENDED_LIMIT_INFORMATION. Commit and hard working-set
    # ceilings both apply to this process only. No descendant is launched.
    job = (ct.c_uint64 * 18)()
    job[2] = 0x100  # JOB_OBJECT_LIMIT_PROCESS_MEMORY
    job[14] = 48 * MIB
    mask, system = ct.c_size_t(), ct.c_size_t()
    if (not _job or not _k.SetInformationJobObject(_job, 9, job, ct.sizeof(job))
            or not _k.AssignProcessToJobObject(_job, _self)
            or not _k.SetProcessWorkingSetSizeEx(_self, ct.c_size_t(MIB), ct.c_size_t(50*MIB), 4)
            or not _k.GetProcessAffinityMask(_self, ct.byref(mask), ct.byref(system))
            or not _k.SetProcessAffinityMask(_self, ct.c_size_t(mask.value & -mask.value))
            or not _k.SetPriorityClass(_self, 0x40)):
        raise ct.WinError(ct.get_last_error())
    peak()


def peak():
    require(_job is not None, "unbounded_process")
    require(not ({"numpy", "cv2"} & set(sys.modules)), "unexpected_import")
    m = (ct.c_uint64 * 9)()
    m[0] = ct.sizeof(m)
    if not _k.K32GetProcessMemoryInfo(_self, m, ct.sizeof(m)):
        raise ct.WinError(ct.get_last_error())
    require(m[1] <= 55*MIB, "peak_working_set")
    return round(m[1] / MIB, 2)
