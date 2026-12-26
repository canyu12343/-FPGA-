"""Freeze geometric predictions on the E97 development roll, no scoring here.

The primary branch sees only the current eight stereo exposures. The optional
offline experiment also sees the approved reference bank, excluding the current
observation. Each method contributes exactly one decision per exposure group.
"""
import argparse
import sys
from collections import Counter
from dataclasses import replace
from pathlib import Path
from time import perf_counter
from unittest.mock import patch

import dev_roll as d
import studio_archive
import studio_batch

from geometry_v11 import field_solve, measure
from geometry_v11.field_lab import solve, walls
from geometry_v11.joint import current, inference
from geometry_v11.optics import bootstrap, native
from geometry_v11.panels import need
from geometry_v11.quality import solid_evidence, visibility
from geometry_v11.v19 import acquire, cold_kernel, refine

DIRECT = ("auto", "six", "refine")
CONTROL = ("with_reference", "reference_refine")


class _SerialReads:
    """Keep archive prefetch outside the timed section, even under CPU load."""
    def __init__(self, **_):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *_):
        return False

    map = staticmethod(map)


def samples():
    with patch.object(studio_batch, "ThreadPoolExecutor", _SerialReads):
        yield from d.samples()


def empty_bank():
    """Use the frozen offline station record, never the currently loaded board."""
    bank = {}
    for name in (studio_archive.EARLY, studio_archive.SESSION):
        for _, frames, cam in studio_archive.bursts(studio_archive.session(name), "empty_ref"):
            digest = d.digest(frames)
            d.require(digest not in bank, "duplicate empty")
            bank[digest] = field_solve.Background(frames, cam)
            d.require(d.digest(frames) == digest, "mutated reference")
    d.require(len(bank) == 6, "incorrect empty bank")
    return bank


def _review(state, frames, mode):
    # Include the independent installation checks. A declined update keeps
    # the seed. A visibility/solid veto remains a refusal in the denominator.
    t = perf_counter()
    keep = replace(state, trace=dict(state.trace))
    try:
        updated = acquire.reviewed(keep, frames, mode)
        result = dict(updated.proposal, decision=keep.trace["review"])
    except measure.NUMERIC as exc:
        result = dict(reason=str(exc)[:72])
    return dict(result, elapsed_ms=1000.*(perf_counter()-t))


def _optional(frames, cam, bank, state, trace, row):
    """Generate one optional proposal with native evidence from the current burst."""
    t = perf_counter()
    audit = dict(bank_size=len(bank))
    row["reference_trace"] = audit
    if (not trace.get("floor_observed") or "zones" in trace or
            (state is None and row["auto"].get("reason") != "missing_views")):
        audit["status"] = "ineligible"
        return row["auto"], row["refine"]
    plane = trace["floor"]
    chart = native.Chart((plane["normal"], plane["height_mm"]), cam)
    ev = state.evidence if state else native.Evidence(frames)
    pair = solve.shot(lambda: walls.solve(chart, plane, frames, ev.eyes, bank))
    audit["status"] = pair.get("reason", "proposal")
    audit["proposal_ms"] = 1000.*(perf_counter()-t)
    if "dims" not in pair:
        return row["auto"], row["refine"]
    try:
        lid = solve.shot(lambda: bootstrap.lid(chart, ev))
        sides = solve.shot(lambda: bootstrap.pairs(chart, ev, frames))
        box = inference.select(solve.combine(pair, lid), sides)
        need("dims" in box, box.get("reason", "missing_views"))
        engine = current.Refit(chart, ev.eyes, *ev.observed, box)
        visibility.check(frames, cam, box)
        solid_evidence.check(box, cam, ev.eyes, ev.observed, refit=engine)
        anchor = acquire.Initial(chart, ev, box, engine, dict(trace))
        audit["accepted"] = True
    except measure.NUMERIC as exc:
        audit["accepted"] = False
        miss = dict(reason=str(exc)[:72])
        return miss, miss
    return box, _review(anchor, frames, "refine")


def predict(frames, cam, references=None):
    t = perf_counter()
    trace = {}
    try:
        # Keep the floor requirement of the original accuracy comparison.
        state = acquire.cold(frames, cam, trace=trace, uprights=False)
    except measure.NUMERIC as exc:
        state = None
        trace["ms"] = 1000.*(perf_counter()-t)
        row = {k: dict(reason=str(exc)[:72]) for k in DIRECT}
    else:
        row = dict(auto=state.proposal, six=_review(state, frames, "six"),
                   refine=_review(state, frames, "refine"))
    row["trace"] = trace
    if references is not None:
        row[CONTROL[0]], row[CONTROL[1]] = _optional(frames, cam, references, state, trace, row)
    return row


def source():
    """Pin all geometry and capture code except unrelated live-only modules.

    Acquisition uses the frozen receiver record. Imports of a new station or
    V19 component during replay change the manifest and invalidate the run.
    """
    imported = {Path(module.__file__).resolve() for name, module in tuple(sys.modules.items())
                if name.startswith(("geometry_v11.studio", "geometry_v11.v19"))
                and getattr(module, "__file__", None)}
    d.require(Path(refine.__file__).resolve() in imported, "missing precision module")
    # Loaded Python modules alone miss the native first-model search. Pin
    # source plus the exact library and stamp in both prediction and grading.
    imported.add(cold_kernel.SOURCE)
    binaries = [native.SO, native.TAG]
    if cold_kernel.library() is not None:
        binaries.extend(cold_kernel.paths())
    files = d.version(Path(__file__), d.ROOT/"software/host_pc/udp_contest_v9.py", *binaries)
    live = ("software/host_pc/geometry_v11/studio/", "software/host_pc/geometry_v11/v19/")
    return {key: value for key, value in files.items()
            if not key.startswith(live) or (d.ROOT/key) in imported}


def main(use_refs=False):
    identity = source()
    d.require(native.connect(), "build verified geometry acceleration first")
    bank = empty_bank() if use_refs else {}
    methods = DIRECT+CONTROL if use_refs else DIRECT
    results = {}
    for key, frames, cam in samples():
        # Digest and group membership remain strictly in the replay layer.
        leave_one_out = [b for k, b in bank.items() if k != key] if use_refs else None
        results[key] = predict(frames, cam, leave_one_out)
    d.require(bank.keys() <= results.keys(), "unknown reference")
    d.require(identity == source(), "mixed source versions")
    for name in methods:
        values = [r[name] for r in results.values()]
        print(name, Counter(v.get("reason", "ok") for v in values),
              "review ms p50 p90 p95 max", d.summary([v["elapsed_ms"] for v in values if "elapsed_ms" in v]))
    d.save("precision_predictions", dict(type="precision_predictions", source=identity,
           rows=results, methods=methods, reference_count=len(bank), development_only=True,
           blind=False, board=False, accuracy_verified=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--reference", action="store_true", help="also test leave-one-out empty references")
    main(parser.parse_args().reference)
