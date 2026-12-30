"""Win64 supervisor. No production imports before the memory and process gates."""
import argparse
import ctypes as c
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

HERE = Path(__file__).resolve().parent
MIB = 1 << 20


def memory(win):
    # PERFORMANCE_INFORMATION, Win64. CommitLimit is system-wide, not job quota.
    data = (c.c_uint64 * 13)()
    if not win.K32GetPerformanceInfo(data, c.sizeof(data)):
        raise c.WinError(c.get_last_error())
    return data[5]*data[10], (data[2]-data[1])*data[10]


def supervise(options):
    if os.name != "nt" or c.sizeof(c.c_void_p) != 8:
        raise SystemExit("Win64 required")
    win = c.WinDLL("kernel32", use_last_error=True)
    ram, commit = memory(win)
    # Tight-room diagnostics use a larger commit reserve, a 15s limit and
    # a hard limit on aggregate private commit, including the headless renderer.
    # These numbers are not the thresholds used for the real camera.
    start, reserve = (2432, 1536) if options.bounded else (2560, 1740.8)
    min_commit = 8192 if options.bounded else 7168
    if options.verify_only:
        # No renderer or browser profile. A smaller aggregate job limit leaves
        # 1 GiB plus 128 MiB for fluctuations even at maximum private commit.
        start, reserve = 1472, 1024
    low = [ram, commit]
    if ram <= start*MIB or commit <= min_commit*MIB:
        raise SystemExit(f"postponed: need {start} MiB physical and {min_commit} MiB commit headroom")
    from shutil import disk_usage
    if min(disk_usage(s).free for s in (HERE, tempfile.gettempdir())) < 20 << 30:
        raise SystemExit("postponed: working and temp disks need 20 GiB free")
    win.CreateJobObjectW.restype = c.c_void_p
    with tempfile.TemporaryDirectory(prefix="pg200-generated-e99-") as scratch:
        handle = c.c_void_p(win.CreateJobObjectW(None, None))
        if not handle:
            raise c.WinError(c.get_last_error())
        child = None
        try:
            # JOBOBJECT_EXTENDED_LIMIT_INFORMATION (x64). KILL_ON_JOB_CLOSE.
            limits = (c.c_uint64 * 18)()
            limits[2] = 0x2000
            if options.bounded:
                limits[2] |= 0x200                  # JOB_OBJECT_LIMIT_JOB_MEMORY
                limits[15] = (320 if options.verify_only else 1152) * MIB
            if not win.SetInformationJobObject(handle, 9, c.byref(limits), c.sizeof(limits)):
                raise c.WinError(c.get_last_error())
            env = dict(os.environ, TEMP=scratch, TMP=scratch, TMPDIR=scratch,
                       PYTHONDONTWRITEBYTECODE="1", PG200_DRAW_RELAY=options.relay)
            for k in ("NODE_OPTIONS", "PWDEBUG", "PLAYWRIGHT_DEBUG_CONTROLLER"):
                env.pop(k, None)
            # Worker blocks on stdin. Never attach to an existing process or profile.
            child = subprocess.Popen([sys.executable, "-B", "-s", "-u", str(HERE/"worker.py")],
                                     env=env, stdin=subprocess.PIPE, cwd=HERE,
                                     creationflags=subprocess.CREATE_NO_WINDOW)
            if not win.AssignProcessToJobObject(handle, c.c_void_p(int(child._handle))):
                raise c.WinError(c.get_last_error())
            deadline = time.monotonic()+options.seconds+(45 if options.bounded else 90)
            with child.stdin:
                child.stdin.write(json.dumps(vars(options)).encode("ascii")+b"\n")
            while child.poll() is None:
                now = time.monotonic()
                ram, commit = memory(win)
                low = [min(low[0],ram), min(low[1],commit)]
                if now >= deadline or ram <= reserve*MIB or commit <= (7168 if options.bounded else 6656)*MIB:
                    raise SystemExit("aborted: deadline" if now >= deadline else "aborted: low memory")
                time.sleep(.1 if options.bounded else .2)
            if child.returncode:
                raise SystemExit("chain worker failed (%d)" % child.returncode)
            # BASIC_ACCOUNTING_INFORMATION, ActiveProcesses at byte offset 40.
            counts = (c.c_uint32 * 12)()
            until = time.monotonic()+2
            while True:
                if not win.QueryInformationJobObject(handle, 1, c.byref(counts), c.sizeof(counts), None):
                    raise c.WinError(c.get_last_error())
                if not counts[10]:
                    break
                if time.monotonic() > until:
                    raise SystemExit("aborted: child did not drain")
                time.sleep(.02)
        finally:
            # On cancellation, wait for our isolated descendants to release
            # the temporary profile before TemporaryDirectory starts cleanup.
            if child is not None:
                counts = (c.c_uint32 * 12)()
                until = time.monotonic()+4
                if win.QueryInformationJobObject(handle, 1, c.byref(counts), c.sizeof(counts), None) and counts[10]:
                    win.TerminateJobObject(handle, 125)
                    while time.monotonic() < until:
                        if not win.QueryInformationJobObject(handle, 1, c.byref(counts), c.sizeof(counts), None):
                            break
                        if not counts[10]:
                            break
                        time.sleep(.04)
                    time.sleep(.15)
            summary = (c.c_uint64*18)()
            if win.QueryInformationJobObject(handle, 9, c.byref(summary), c.sizeof(summary), None):
                print("lab_mib", json.dumps(dict(physical_min=low[0]//MIB,
                      commit_headroom_min=low[1]//MIB,job_peak=summary[17]//MIB)),
                      file=sys.stderr, flush=True)
            win.CloseHandle(handle)
            if child is not None:
                if child.stdin and not child.stdin.closed:
                    child.stdin.close()
                if child.poll() is None:
                    child.kill()
                child.wait(timeout=5)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", action="store_true", required=True,
                        help="explicitly start a temporary generated stream")
    parser.add_argument("--relay", choices=["0", "watch", "1"], default="0")
    parser.add_argument("--seconds", type=int, default=15)
    parser.add_argument("--slab", action="store_true")
    parser.add_argument("--eyes", choices=["frozen","noisy"], default="frozen",
                        help="repeat the stereo pair as a negative control, or redraw both analytic eyes")
    parser.add_argument("--bounded", action="store_true",
                        help="short diagnostic only, cap entire job commit to 1152 MiB")
    parser.add_argument("--verify-only", action="store_true",
                        help="use one local HTTP reader, no browser or drawing")
    args = parser.parse_args()
    if args.verify_only:
        if args.slab or args.relay!='0':
            parser.error('verification client is serial and does not use a slab')
        args.bounded=True
    if not 10 <= args.seconds <= 120:
        parser.error("use a full observation interval of 10..120 seconds")
    if args.bounded and args.seconds > 15:
        parser.error("bounded diagnostics are limited to 15s")
    supervise(args)
