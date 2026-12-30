"""One VGA placement at a time. No PDS, parallel solvers or stored imagery."""
import ctypes as ct
import os
import shutil
import site
import sys
from time import monotonic, sleep
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'range_move'))
from real_runtime import budget


def room():
    # Never retain a window under sustained pressure. The common budget
    # still enforces 1.2 GiB physical and 7 GiB system commit headroom.
    t=monotonic()+12.
    p=(ct.c_uint64*13)()
    while True:
        if not budget.kernel.K32GetPerformanceInfo(p,ct.sizeof(p)):
            raise ct.WinError(ct.get_last_error())
        free=p[5]*p[10]//budget.MIB
        commit=(p[2]-p[1])*p[10]//budget.MIB
        if free>=1250 and commit>=7168:
            return budget.check()
        if free<1040 or commit<7168 or monotonic()>t:
            raise SystemExit('postpone_low_ram')
        sleep(.5)


def start():
    if not sys.dont_write_bytecode or not sys.flags.utf8_mode:
        raise SystemExit("use -B -X utf8")
    if sys.flags.no_user_site:
        sys.path.append(site.getusersitepackages())
    for name in ("NUMBA_NUM_THREADS","OPENCV_FOR_THREADS_NUM"):
        os.environ[name]="1"
    # A single exposure group and one immutable layout. Budget for the
    # entire private commit cap PLUS a 1.25 GiB physical / 7 GiB system
    # commit reserve at admission. Grading never decodes a stereo pair.
    budget.LIMIT=(160 if sys.flags.no_user_site else 216)*budget.MIB
    budget.reserve()
    room()
    p=(ct.c_uint64*13)()
    if not budget.kernel.K32GetPerformanceInfo(p,ct.sizeof(p)):
        raise ct.WinError(ct.get_last_error())
    if (p[5]*p[10]<1280*budget.MIB+budget.LIMIT
            or (p[2]-p[1])*p[10]<7*1024**3+budget.LIMIT
            or min(shutil.disk_usage(x).free for x in (Path.cwd(),'C:/'))<20*1024**3):
        raise SystemExit("postpone_low_headroom")
    import cv2
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    cv2.setRNGSeed(1703)
    room()
