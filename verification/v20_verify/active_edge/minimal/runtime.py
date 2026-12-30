"""Win64, pure NumPy scoring only. One idle core, no desktop, cv2 or FPGA."""
import ctypes as ct
import os
from pathlib import Path
import shutil
import sys
import time

MIB = 1 << 20
peak = 0
LIMIT = 96 * MIB


def room(first=False):
    global peak
    perf = (ct.c_uint64*13)()
    summary = (ct.c_uint64*18)()
    wait = time.monotonic()+60.
    while True:
        if not win.K32GetPerformanceInfo(perf,ct.sizeof(perf)):
            raise ct.WinError(ct.get_last_error())
        if not win.QueryInformationJobObject(job,9,ct.byref(summary),ct.sizeof(summary),None):
            raise ct.WinError(ct.get_last_error())
        peak=max(peak,summary[17])
        free=perf[5]*perf[10]//MIB
        commit=(perf[2]-perf[1])*perf[10]//MIB
        if peak>LIMIT or commit<7168 or free<900:
            raise SystemExit('postpone_low_ram')
        if free>=(1152 if first else 1024) and commit>=7320:
            return dict(job_peak_mib=round(peak/MIB,1))
        if first or time.monotonic()>wait:
            raise SystemExit('postpone_low_physical')
        time.sleep(1.)


def start():
    global win, job
    if (os.name!='nt' or not sys.flags.no_user_site or not sys.dont_write_bytecode or
            ct.sizeof(ct.c_void_p)!=8):
        raise SystemExit('Win64 -s -B required')
    if min(shutil.disk_usage(k).free for k in ('C:/',Path.cwd()))<20<<30:
        raise SystemExit('low_disk')
    for name in ('MKL_NUM_THREADS','OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','NUMEXPR_NUM_THREADS'):
        os.environ[name]='1'
    win=ct.WinDLL('kernel32',use_last_error=True)
    win.GetCurrentProcess.restype=win.CreateJobObjectW.restype=ct.c_void_p
    proc=ct.c_void_p(win.GetCurrentProcess())
    job=ct.c_void_p(win.CreateJobObjectW(None,None))
    limits=(ct.c_uint64*18)()
    limits[2],limits[14],limits[15]=0x300,LIMIT,LIMIT
    allowed,system=ct.c_size_t(),ct.c_size_t()
    if (not job or not win.SetInformationJobObject(job,9,ct.byref(limits),ct.sizeof(limits))
            or not win.AssignProcessToJobObject(job,proc)
            or not win.GetProcessAffinityMask(proc,ct.byref(allowed),ct.byref(system))
            or not win.SetProcessAffinityMask(proc,ct.c_size_t(1<<(allowed.value.bit_length()-1)))
            or not win.SetPriorityClass(proc,0x40)):
        raise ct.WinError(ct.get_last_error())
    room(True)
    import site
    sys.path.append(site.getusersitepackages())
