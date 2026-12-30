"""Complete the immutable roof_score audit with post-label SHA checks.

The originally bound scorer called seq.authorized twice, the second time
after accessing the development owner. The reader correctly refused.
Keep its original bytes and every output. Here the final check uses the
same receipt method as planar_boundary/sequence_score.py.
"""
from argparse import ArgumentParser
from pathlib import Path
import sys
from roof_score import audit, judge, run
from ledger import digest, ensure, frozen, output, path, save, unchanged


def released():
    """Drop temporary solver buffers before holding the same memory gate."""
    import gc
    import time
    import psutil
    gc.collect()
    for _ in range(80):
        if psutil.virtual_memory().available >= 2540 * 1048576:
            break
        time.sleep(1.)
    return run.seq.room()


def receipts(doc):
    d = path(output(doc["planar"]), "counterfactual.json")
    book = frozen(d, doc["planar_sha"])
    p = path(output(book["ordinary"]), "geometry.json")
    geometry = frozen(p, book["ordinary_sha"])
    s = path(output(geometry["scan"]), "scan.json")
    return {d: doc["planar_sha"], p: book["ordinary_sha"], s: geometry["scan_sha"]}


def grade(label, seal):
    ensure(sys.dont_write_bytecode and "movie_stage" not in sys.modules, "scope")
    run.seq.room()
    d = output(label)
    file = path(d, "counterfactual.json")
    ensure(not path(d, "quality.json").exists(), "already_graded")
    doc = frozen(file, seal)
    locked = receipts(doc)
    locked[file] = seal
    script = Path(__file__).resolve()
    locked[script] = digest(script)
    cases, scan, meta = audit(doc)
    ensure(
        "movie_stage" not in sys.modules and digest(file) == seal, "changed_prediction"
    )
    released()
    # This is the first query to the synthetic development owner.
    from movie_stage import private_plan

    owner = private_plan(scan["suite"], meta["source"])
    reports = {k: judge.metrics(v, scan, owner) for k, v in cases.items()}
    ref = reports["ordinary"]
    ensure(
        all(r["selection"] == ref["selection"] for r in reports.values()),
        "different_stops",
    )
    summary = dict(
        prediction=seal,
        planar=doc["planar_sha"],
        source=meta["source"],
        selection=ref["selection"],
        publication=False,
        synthetic=True,
        physical=False,
        blind=False,
        limit_pct=judge.LIMIT,
        order=judge.KEYS,
        peak_mib=released(),
    )
    for key, result in reports.items():
        summary[key] = {k: result["joint"][k] for k in ("shape", "linked")}
        linked = summary[key]["linked"]
        print(
            key,
            linked["geometry"],
            linked["screen"],
            linked["all_five"],
            linked["including_motion"],
        )
    unchanged(doc["versions"])
    ensure(all(digest(f) == h for f,h in locked.items()), "changed_predictions")
    summary["finalizer"] = locked[script]
    ensure(digest(file) == seal, "changed_results")
    print("SCORED", label, save(d, "quality.json", summary))


if __name__ == "__main__":
    parser = ArgumentParser()
    parser.add_argument("label")
    parser.add_argument("seal")
    grade(**vars(parser.parse_args()))
