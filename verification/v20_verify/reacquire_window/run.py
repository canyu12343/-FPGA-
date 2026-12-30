"""Run only the tiny offline experiment on a low-priority, single-core Win64 job."""
import ctypes as ct
import os
import sys

MIB = 1 << 20
LIMIT = 96*MIB


class Limits(ct.Structure):
    _fields_ = [("time", ct.c_int64*2), ("flags", ct.c_uint32), ("min", ct.c_size_t),
                ("max", ct.c_size_t), ("count", ct.c_uint32), ("mask", ct.c_size_t),
                ("priority", ct.c_uint32), ("scheduling", ct.c_uint32), ("io", ct.c_uint64*6),
                ("process", ct.c_size_t), ("job", ct.c_size_t), ("peak", ct.c_size_t),
                ("combined", ct.c_size_t)]


def reserve():
    if os.name != "nt" or ct.sizeof(Limits) != 144:
        raise SystemExit("Win64 resource guard required")
    k = ct.WinDLL("kernel32", use_last_error=True)
    k.GetCurrentProcess.restype = k.CreateJobObjectW.restype = ct.c_void_p
    me = ct.c_void_p(k.GetCurrentProcess())
    job = ct.c_void_p(k.CreateJobObjectW(None, None))
    spec = Limits(flags=0x300, process=LIMIT, job=LIMIT)
    mask, system = ct.c_size_t(), ct.c_size_t()
    if (not job or not k.SetPriorityClass(me, 0x40)
            or not k.GetProcessAffinityMask(me, ct.byref(mask), ct.byref(system))
            or not k.SetProcessAffinityMask(me, ct.c_size_t(mask.value & -mask.value))
            or not k.SetInformationJobObject(job, 9, ct.byref(spec), ct.sizeof(spec))
            or not k.AssignProcessToJobObject(job, me)):
        raise ct.WinError(ct.get_last_error())

    def check():
        info, proc = (ct.c_uint64*13)(), (ct.c_uint64*9)()
        proc[0] = ct.sizeof(proc)
        if (not k.K32GetPerformanceInfo(info, ct.sizeof(info))
                or not k.K32GetProcessMemoryInfo(me, proc, ct.sizeof(proc))
                or not k.QueryInformationJobObject(job, 9, ct.byref(spec), ct.sizeof(spec), None)):
            raise ct.WinError(ct.get_last_error())
        free = info[5]*info[10]
        if free <= 2.2*(1 << 30):
            raise SystemExit(f"postpone, available {free/MIB:.1f} MiB")
        if max(proc[1], spec.combined) >= LIMIT:
            raise MemoryError("experiment exceeded memory budget")
        return f"RAM free {free/MIB:.1f} MiB, peak WS {proc[1]/MIB:.1f} MiB, job {spec.combined/MIB:.1f} MiB"
    check()
    return check


if __name__ == "__main__":
    guard = reserve()
    import timing
    if sys.argv[1:] == ["--project"]:
        print(timing.project(), end="")
    else:
        if sys.argv[1:] not in ([], ["--sealed"]):
            raise SystemExit("run.py [--sealed | --project]")
        import unittest
        import test_window
        snapshot = (timing.HERE/"observed.csv").read_text("ascii")
        if "--sealed" in sys.argv:
            timing.require(snapshot == timing.project(), "projection changed")
            print("Pinned station receipt matches all projected fields")
        suite = unittest.defaultTestLoader.loadTestsFromModule(test_window)
        guard()
        if not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful():
            raise SystemExit(1)
        timing.summary(timing.read(snapshot))
        print(guard())
