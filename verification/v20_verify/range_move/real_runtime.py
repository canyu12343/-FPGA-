"""Local guard. Run before loading numerical modules."""
from pathlib import Path
import ctypes as ct
import os
import site
import sys

HERE=Path(__file__).resolve().parent
V=HERE.parent
sys.path[:0]=[str(V/"center_ray"),str(V)]
from rim_accelerate import budget


def room(first=False):
    stats=budget.check()
    p=(ct.c_uint64*13)()
    if not budget.kernel.K32GetPerformanceInfo(p,ct.sizeof(p)):
        raise ct.WinError(ct.get_last_error())
    if p[5]*p[10] < (1950 if first else 1500)*budget.MIB:
        raise SystemExit('postpone_low_ram')
    return stats


def start():
    if not sys.dont_write_bytecode or not sys.flags.utf8_mode:
        raise SystemExit("use -B -X utf8")
    if sys.flags.no_user_site:
        sys.path.append(site.getusersitepackages())
    os.environ['NUMBA_NUM_THREADS']=os.environ['OPENCV_FOR_THREADS_NUM']='1'
    budget.LIMIT=232*budget.MIB
    budget.reserve()
    room(True)
    import cv2
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    cv2.setRNGSeed(1703)
    room()
