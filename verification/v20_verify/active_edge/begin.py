"""Small pure numerical experiment. Single core, isolated low-priority Win64 job."""
import ctypes as ct
from pathlib import Path
import sys
import time

HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE.parent),str(HERE.parent/'tour'),str(HERE.parents[2]/'software/host_pc')]
from rim_accelerate import budget


def room(first=False):
    info=(ct.c_uint64*13)()
    deadline=time.monotonic()+180.
    # Pause the small worker between cases during short foreground bursts.
    # Exit rather than sit on memory under sustained or severe pressure.
    while True:
        if not budget.kernel.K32GetPerformanceInfo(info,ct.sizeof(info)):
            raise ct.WinError(ct.get_last_error())
        free=info[5]*info[10]/budget.MIB
        commit=(info[2]-info[1])*info[10]/budget.MIB
        if free>=(1460 if first else 1280) and commit>=7200:
            return budget.check()
        if first or free<1024 or commit<7168 or time.monotonic()>deadline:
            raise SystemExit('postpone_low_physical')
        time.sleep(1.)


def start():
    if not sys.flags.no_user_site or not sys.dont_write_bytecode:
        raise SystemExit('use -s -B')
    budget.LIMIT=156*budget.MIB
    budget.reserve()
    room(True)
    # The workstation carries cv2 in the per-user directory. Do not run any
    # .pth files or change NumPy precedence when exposing this wheel.
    import site
    sys.path.append(site.getusersitepackages())
    import cv2
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    room()
