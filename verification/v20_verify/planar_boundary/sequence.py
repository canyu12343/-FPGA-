"""A preregistered contender on the same automatic 720p requests.

No view labels, pose plan, selected angle, or previous model enter observation.
Only replay the two fixed analysis passes after the ordinary solution is sealed.
"""
from argparse import ArgumentParser
import json
from pathlib import Path
import sys
from time import perf_counter

HERE = Path(__file__).resolve().parent
VERIFY = HERE.parent
sys.path[:0] = [str(VERIFY/"in_motion"), str(VERIFY)]
import ledger
import predict as reference
from ledger import ensure, mr, np, path, output, pulses, frozen, unchanged
from geometry_v11.v20 import constrained, hd, still_fast
from planar_boundary import split


def versions():
    names = [Path(__file__), HERE/"sequence_score.py", HERE/"split.py",
             HERE/"observed.py", VERIFY/"extent_diagnosis"/"access.py",
             VERIFY/"extent_diagnosis"/"probe.py", VERIFY/"movie_live"/"audit_playback.py",
             VERIFY/"in_motion"/"predict.py", VERIFY/"in_motion"/"judge.py",
             VERIFY/"in_motion"/"alt.py", Path(mr.codec.__file__)]
    ensure(Path(reference.__file__) == VERIFY/"in_motion"/"predict.py", "wrong_solver")
    return ledger.versions(*names)


def room():
    import psutil
    mem = psutil.Process().memory_info()
    used = getattr(mem, "peak_wset", mem.rss) / 1048576.
    ensure(used < 510., "peak_memory")
    ensure(psutil.virtual_memory().available > 2450*1048576, "low_memory")
    return round(used, 2)


def authorized(label, seal):
    baseline = frozen(path(output(label), "geometry.json"), seal)
    unchanged(baseline["versions"])
    scan, meta = pulses(path(output(baseline["scan"]), "scan.json"), baseline["scan_sha"])
    ensure(scan["suite"] == "movie_a" and scan["shard"] is None and
           meta["frame_count"] == mr.COUNT and meta["first_index"] == 0 and
           meta["synthetic"] and not meta["physical"] and not meta["blind"] and
           baseline["synthetic"] and not baseline["physical"] and not baseline["blind"] and
           baseline["source"] == meta["source"] and not baseline["metric_authorized"]
           and not baseline["identity_verified"], "not_an_automatic_full_development_run")
    return baseline, scan, meta


def observed(first, cam):
    """No tails, grades or baseline decisions are arguments of this operation."""
    ordinary = still_fast.prepare(first, cam)
    if ordinary.reason != "no_supported_transition":
        return ordinary, dict(fallback=False)
    new, record = split.prepare(first, cam)
    ensure(record["fallback"] and new.signatures == ordinary.signatures, "wrong_fallback")
    if not new.ordinary:
        # A failed extra search cannot replace even a partial observation.
        return ordinary, dict(record, unresolved=new.reason)
    ensure(len(record["checks"]) == 3 and
           split.consensus(record["checks"]) == record["drift"], "unverified_boundary")
    return new, record


def read_and_freeze(firsts, cam):
    """The full and split checks run before any access to LIVE."""
    ensure(len(firsts) == 3 and all(len(r) == 8 for r in firsts), "wrong_burst_count")
    visits, notes = [], []
    for first in firsts:
        shot, trace = observed(first, cam)
        visits.append(shot)
        notes.append(trace)
    plan = constrained.freeze(visits, confirmed=True, same_support=True)
    return plan, hd._plain(notes)


def check_tails(plan, shots):
    tails = [[(f["disp_q"], f["conf"]) for f in shot[8:]] for shot in shots]
    return hd._plain(constrained.review(plan, tails, independent=True))


def predict(shots, cam):
    if len(shots) != 3 or not all(len(x) == 11 for x in shots):
        return dict(skipped="incomplete_stops"), []
    start = perf_counter()
    plan, trace = read_and_freeze([shot[:8] for shot in shots], cam)
    done = perf_counter()
    review = check_tails(plan, shots)
    return dict(frozen=plan.payload.decode("utf8"), review=review, fit_ms=1000*(done-start),
                review_ms=1000*(perf_counter()-done)), trace


def same_selection(ordinary, shots, evidence):
    actual = hd._plain(evidence)
    for key in ("trace", "result", "intervals"):
        ensure(actual[key] == ordinary["temporal"][key], "motion_changed")
    ensure([len(v) for v in shots] == ordinary["counts"], "missing_history")


def same_unaffected(ordinary, trial, trace):
    if "skipped" in ordinary:
        ensure(trial == ordinary and trace == [], "invented_stops")
        return
    a, b = (json.loads(x["frozen"])["independent"] for x in (ordinary, trial))
    ensure(len(a) == len(b) == len(trace) == 3, "wrong_stops")
    for before, after, note in zip(a, b, trace, strict=True):
        if note["fallback"]:
            ensure(not before["original_available"] and
                   before["reason"] == "no_supported_transition", "replaced_original")
            if "unresolved" not in note:
                ensure(after["original_available"] and len(note["checks"]) == 3
                       and note["drift"] == split.consensus(note["checks"]), "changed_checks")
                continue
        ensure(before == after, "changed_untouched_view")


def run(label, seal, target):
    ensure(sys.dont_write_bytecode and "movie_stage" not in sys.modules, "predictor_isolation")
    room()
    ordinary, scan, meta = authorized(label, seal)
    sources = versions()
    shots, evidence = reference.prepare(scan, meta)
    same_selection(ordinary, shots, evidence)
    trial, trace = predict(shots, meta["cam"])
    same_unaffected(ordinary["constrained"], trial, trace)
    unchanged(sources)
    ensure("movie_stage" not in sys.modules, "predictor_isolation")
    doc = dict(ordinary=label, ordinary_sha=seal, source=meta["source"],
               trial=trial, trace=trace, versions=sources, publish=False,
               claims_identity=False, synthetic=True, peak_mib=room())
    sig = ledger.save(output(target, create=True), "counterfactual.json", doc)
    print("FALLBACK", [t["fallback"] for t in trace])
    print("PLANAR", target, sig)


if __name__ == "__main__":
    ap = ArgumentParser()
    for name in ("label", "seal", "target"):
        ap.add_argument(name)
    run(**vars(ap.parse_args()))
