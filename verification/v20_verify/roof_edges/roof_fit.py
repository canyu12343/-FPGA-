"""Blind-to-label 720p development trial. Acquire only from sealed motion stops."""

from argparse import ArgumentParser
from pathlib import Path
import json
import sys
from time import perf_counter

HERE = Path(__file__).resolve().parent
VERIFY = HERE.parent
sys.path[:0] = [str(VERIFY / "planar_boundary"), str(VERIFY / "in_motion")]
import sequence as seq
from ledger import ensure, frozen, output, path, save, unchanged
from geometry_v11.v20 import hd, still_fast
from geometry_v11.v20.roof_edges import observe

ARMS = ("rescue", "roof_first")


def versions():
    files = [Path(__file__), HERE / "roof_score.py", Path(seq.__file__)]
    ensure(files[-1] == VERIFY / "planar_boundary" / "sequence.py", "changed_reference")
    return dict(seq.versions(), **seq.ledger.versions(*files))


def acquire(first, cam, *, primary=True):
    """Return the rescue and priority controls, with no cross-view seeding."""
    old, note = seq.observed(first, cam)
    info = dict(planar=note, base=old.reason)
    if primary and old.ordinary:
        return old, old, info
    fallback, receipt = observe.prepare(first, cam)
    ensure(fallback.signatures == old.signatures, "nonidentical_exposures")
    info.update(roof=receipt, reason=fallback.reason, used=fallback.ordinary)
    if not fallback.ordinary:
        return old, old, info
    ensure(len(receipt["checks"]) == 3 and receipt["drift"] <= 0.50, "unstable_roof")
    return old if old.ordinary else fallback, fallback, info


def heads(firsts, cam):
    ensure(len(firsts) == 3 and all(len(x) == 8 for x in firsts), "missing_first")
    results = [acquire(first, cam, primary=False) for first in firsts]
    plans = {}
    for i, arm in enumerate(ARMS):
        visits = [row[i] for row in results]
        plans[arm] = still_fast.freeze(
            visits, confirmed=True, same_support=True, ablate=False
        )
    return plans, hd._plain([row[2] for row in results])


def unchanged_observations(reference, trials, trace):
    before = json.loads(reference["frozen"])["independent"]
    ensure(
        set(trials) == set(ARMS) and len(before) == len(trace) == 3, "missing_control"
    )
    for arm in ARMS:
        after = json.loads(trials[arm]["frozen"])["independent"]
        for a, b, note in zip(before, after, trace, strict=True):
            ensure(note["base"] == a["reason"], "wrong_reference")
            changed = bool(
                note["used"] and (arm == "roof_first" or not a["original_available"])
            )
            if changed:
                ensure(
                    b["original_available"]
                    and b["reason"] == "ok"
                    and len(note["roof"]["checks"]) == 3
                    and note["roof"]["drift"] <= 0.5,
                    "unsupported_intervention",
                )
            else:
                ensure(a == b, "overwritten_observation")


def verify(label, seal):
    book = frozen(path(output(label), "counterfactual.json"), seal)
    ensure(
        book["synthetic"] and not book["claims_identity"] and not book["publish"],
        "wrong_experiment",
    )
    unchanged(book["versions"])
    baseline, scan, meta = seq.authorized(book["ordinary"], book["ordinary_sha"])
    ensure(
        book["source"] == baseline["source"] and baseline["counts"] == [11, 11, 11],
        "incomplete_stops",
    )
    seq.same_unaffected(baseline["constrained"], book["trial"], book["trace"])
    return book, baseline, scan, meta


def run(label, seal, target):
    ensure(sys.dont_write_bytecode and "movie_stage" not in sys.modules, "isolation")
    seq.room()
    book, baseline, scan, meta = verify(label, seal)
    sources = versions()
    shots, evidence = seq.reference.prepare(scan, meta)
    seq.same_selection(baseline, shots, evidence)
    t0 = perf_counter()
    # No tail is supplied until *both* plans have been frozen.
    plans, trace = heads([row[:8] for row in shots], meta["cam"])
    t1 = perf_counter()
    trials = {
        arm: dict(
            frozen=item.payload.decode("utf8"), review=seq.check_tails(item, shots)
        )
        for arm, item in plans.items()
    }
    unchanged_observations(book["trial"], trials, trace)
    ensure("movie_stage" not in sys.modules, "isolation")
    unchanged(sources)
    doc = dict(
        planar=label,
        planar_sha=seal,
        source=meta["source"],
        versions=sources,
        arms=trials,
        trace=trace,
        publish=False,
        identity=False,
        synthetic=True,
        both_ms=round(1000 * (t1 - t0), 2),
        review_ms=round(1000 * (perf_counter() - t1), 2),
        peak_mib=seq.room(),
    )
    result = save(output(target, create=True), "counterfactual.json", doc)
    print(
        "roof", [r["reason"] for r in trace], "peak", doc["peak_mib"], "MiB", flush=True
    )
    print("ROOF", target, result)


if __name__ == "__main__":
    parser = ArgumentParser()
    for field in ("label", "seal", "target"):
        parser.add_argument(field)
    run(**vars(parser.parse_args()))
