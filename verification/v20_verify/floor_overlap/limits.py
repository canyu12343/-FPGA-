"""Install the offline guard before importing NumPy or OpenCV."""
import ctypes as ct
from pathlib import Path
import site
import sys
from time import monotonic

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent/"real_rim"), str(HERE.parent/"deadline"),
                str(HERE.parents[2]/"software/host_pc")]
import core_split
import memory_guard as memory


def start():
    global mask, deadline
    if not (sys.flags.no_user_site and sys.dont_write_bytecode
            and {"numpy", "cv2"}.isdisjoint(sys.modules)):
        raise SystemExit("start_a_fresh_python_-s_-B")
    memory.LIMIT = 240 * memory.MiB
    memory.restrict()
    cores, allowed = core_split.topology()
    eligible = sorted(((-rank, a & -a) for rank, siblings in cores
                       if (a := siblings & allowed)))
    if len(eligible) < 2:
        raise SystemExit("need_two_distinct_physical_cores")
    mask = eligible[0][1] | eligible[1][1]
    k, proc = memory.kernel, memory.this
    if not (k.SetPriorityClass(proc, 0x40) and k.SetProcessAffinityMask(proc, ct.c_size_t(mask))):
        raise ct.WinError(ct.get_last_error())
    deadline = monotonic() + 90.
    check()
    sys.path.append(site.getusersitepackages())


def check():
    k, proc = memory.kernel, memory.this
    info = (ct.c_uint64 * 13)()
    current, system = ct.c_size_t(), ct.c_size_t()
    if (not k.K32GetPerformanceInfo(info, ct.sizeof(info))
            or not k.GetProcessAffinityMask(proc, ct.byref(current), ct.byref(system))):
        raise ct.WinError(ct.get_last_error())
    if current.value != mask or k.GetPriorityClass(proc) != 0x40:
        raise SystemExit("lost_binding")
    if info[5]*info[10] <= (5 << 29) or (info[2]-info[1])*info[10] <= (7 << 30):
        raise SystemExit("postpone_low_ram")
    if monotonic() >= deadline:
        raise SystemExit("trial_time_limit")
    return memory.peak()
