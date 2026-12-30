"""One pass. Sealed E97 development only, no label access or fitting by box."""
from collections import Counter
import ctypes as ct
import os
from pathlib import Path
import re
import site
import sys
from time import perf_counter

HERE = Path(__file__).resolve().parent
V = HERE.parent
sys.path[:0] = [str(V/"center_ray"), str(V)]
from rim_accelerate import budget


def room(initial=False):
    peak = budget.check()
    info = (ct.c_ulonglong*13)()
    if not budget.kernel.K32GetPerformanceInfo(info, ct.sizeof(info)):
        raise ct.WinError(ct.get_last_error())
    if info[5]*info[10] < (2048 if initial else 1550)*budget.MIB:
        raise SystemExit("postpone_single_pass")
    return peak


def start():
    if not sys.dont_write_bytecode or os.name != "nt":
        raise SystemExit("use Win64 Python with -B")
    if sys.flags.no_user_site:
        sys.path.append(site.getusersitepackages())
    os.environ["NUMBA_NUM_THREADS"] = os.environ["OPENCV_FOR_THREADS_NUM"] = "1"
    budget.LIMIT = 224*budget.MIB
    budget.reserve()
    room(initial=True)
    import cv2
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    cv2.setRNGSeed(1703)


if __name__ == "__main__":
    start()

from experiment import (d, native, tr, observations, ungraded, reference, refit, save,
                        need, np, read, ROOT, PRIOR, measure, sources, duel_mv)
import grid_rays
from transfer import shifts

SCHEME = "registered_grid_development_only_1"
ARMS = ("refine", "corrected", "reverse", "carry", "reverse_carry")


def files():
    extra = d.version(*HERE.glob("*.py"), *grid_rays.SOURCES, Path(budget.__file__))
    return {**sources(), **extra}


def path(key):
    need(re.fullmatch("[a-z0-9_]{1,24}", key), "bad_key")
    folder = ROOT/".sim_out/v20/grid_rays"/key
    need(folder.resolve() == folder, "redirected")
    return folder


def solve(frames, cam, grid):
    # No identifier, distance tier, appearance label or plan enters this call.
    _, state, base = tr.anchors(frames, dict(cam))
    row = dict(refine=base, carry=base, reverse_carry=base)
    diag = {}
    if state is None:
        row.update(corrected=base, reverse=base)
        diag["outcome"] = "no_anchor"
    else:
        try:
            pair, diag = shifts(state, grid, refit.transfer)
            row["corrected"], row["reverse"] = (tr.shape(x, cam) for x in pair)
        except measure.NUMERIC as exc:
            refused = str(exc)[:80] or "no_evidence"
            row.update(corrected=dict(reason=refused), reverse=dict(reason=refused))
            diag["outcome"] = "no_pair"
        else:
            diag["outcome"] = "paired"
            for arm, result in (("corrected", "carry"), ("reverse", "reverse_carry")):
                try:
                    verified = duel_mv.validate(frames, state.chart, base, row[arm],
                                                state.evidence, state.proposal["method"])
                except measure.NUMERIC as exc:
                    diag[result] = str(exc)[:80] or "not_verified"
                else:
                    need(verified == row[arm], "changed_candidate")
                    row[result] = verified
                    diag[result] = "verified"
        need(tr.shape(state.proposal, cam) == base, "changed_anchor")
    row["diagnostic"] = diag
    return row


def run(key):
    dest = path(key)
    need(not dest.exists() and not sys.flags.no_user_site and np.__version__ == "2.0.2"
         and ungraded() and "score_center" not in sys.modules and native.connect()
         and d.cv2.getNumThreads() == 1, "isolated_fit_required")
    old, cam = reference()
    frozen = files()
    grid = grid_rays.load(cam)
    rows = {}
    begin = perf_counter()
    for uid, frames, camera in observations.samples():
        room()
        need(ungraded() and cam == camera and uid in old and uid not in rows
             and len(frames) == 8 and d.digest(frames) == uid, "changed_stream")
        row = solve(frames, cam, grid)
        need(d.digest(frames) == uid and row["refine"] == old[uid], "different_baseline")
        rows[uid] = row
        del frames
        if len(rows) % 9 == 0:
            print("checked", len(rows), room(), flush=True)
    need(len(rows) == 27 and set(rows) == set(old) and ungraded()
         and files() == frozen and reference() == (old, cam), "changed_inputs")
    for k in ("outcome", "carry", "reverse_carry"):
        print(k, dict(Counter(v["diagnostic"].get(k, "none") for v in rows.values())))
    peak = room()
    dest.mkdir(parents=True, exist_ok=False)
    save(dest/"prediction.json", dict(scheme=SCHEME, prior=PRIOR, grid_sha=grid_rays.GRID_SHA,
         arms=ARMS, rows=rows, sources=frozen, numpy=np.__version__, exposures=216,
         development_only=True, publishable=False, board=False, blind=False, latency_verified=False,
         elapsed_s=perf_counter()-begin, peak=peak))


if __name__ == "__main__":
    key, = sys.argv[1:]
    run(key)
