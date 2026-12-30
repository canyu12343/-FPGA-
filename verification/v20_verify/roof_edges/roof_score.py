"""Rebuild the observations and recheck tails before authorizing label access."""

from argparse import ArgumentParser
import sys

import roof_fit as run
import sequence_score as reference
from ledger import digest, ensure, frozen, output, path, save, unchanged
import judge


def audit(proposal):
    ensure(
        proposal["synthetic"] and not proposal["identity"] and not proposal["publish"],
        "incorrect_claims",
    )
    unchanged(proposal["versions"])
    ensure(proposal["versions"].items() >= run.versions().items(), "unbound_solver")
    witness, baseline, scan, meta = run.verify(
        proposal["planar"], proposal["planar_sha"]
    )
    ensure(proposal["source"] == meta["source"], "wrong_movie")
    shots, evidence = run.seq.reference.prepare(scan, meta)
    planar = reference.validate_pair(witness, baseline, scan, meta, shots, evidence)
    trials = proposal["arms"]
    run.unchanged_observations(witness["trial"], trials, proposal["trace"])
    plans, notes = run.heads([s[:8] for s in shots], meta["cam"])
    ensure(notes == proposal["trace"], "changed_roof_checks")
    cases = dict(ordinary=baseline, planar=planar)
    for arm, trial in trials.items():
        ensure(plans[arm].payload == trial["frozen"].encode("utf8"), "changed_fit")
        item = dict(baseline, constrained=trial)
        judge.validate(item, scan, meta)
        reference.verify_tails(arm, trial, shots)
        cases[arm] = item
    return cases, scan, meta


def grade(label, seal):
    ensure(sys.dont_write_bytecode and "movie_stage" not in sys.modules, "scope")
    run.seq.room()
    d = output(label)
    file = path(d, "counterfactual.json")
    ensure(not path(d, "quality.json").exists(), "already_graded")
    doc = frozen(file, seal)
    cases, scan, meta = audit(doc)
    ensure(
        "movie_stage" not in sys.modules and digest(file) == seal, "changed_prediction"
    )
    run.seq.room()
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
        peak_mib=run.seq.room(),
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
    run.verify(doc["planar"], doc["planar_sha"])
    ensure(digest(file) == seal, "changed_results")
    print("SCORED", label, save(d, "quality.json", summary))


if __name__ == "__main__":
    parser = ArgumentParser()
    parser.add_argument("label")
    parser.add_argument("seal")
    grade(**vars(parser.parse_args()))
