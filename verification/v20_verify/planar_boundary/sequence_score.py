"""Retest both sealed hypotheses before consulting the synthetic owner."""
from argparse import ArgumentParser
from hashlib import sha256
import sys

import sequence as seq
from ledger import ensure, digest, frozen, output, path, save, unchanged
import judge


def verify_tails(role, trial, shots):
    if "skipped" in trial:
        ensure(trial == dict(skipped="incomplete_stops") and
               [len(x) for x in shots] != [11, 11, 11], "false_skip")
        return
    data = trial["frozen"].encode("utf8")
    plan = seq.constrained.Plan(data, sha256(data).hexdigest())
    ensure(trial["review"] == seq.check_tails(plan, shots), "recheck_"+role)


def validate_pair(proposal, baseline, scan, meta, shots, evidence):
    ensure(proposal["synthetic"] is True and proposal["publish"] is False
           and proposal["claims_identity"] is False and proposal["source"] == meta["source"],
           "changed_claims")
    trial = proposal["trial"]
    candidate = dict(baseline, constrained=trial)
    seq.same_selection(baseline, shots, evidence)
    seq.same_unaffected(baseline["constrained"], trial, proposal["trace"])
    for role, doc in (("baseline", baseline), ("candidate", candidate)):
        judge.validate(doc, scan, meta)
        verify_tails(role, doc["constrained"], shots)
    if "frozen" in trial:
        # Rebuild with the exact same first eights. No tail can leak into a fit.
        plan, notes = seq.read_and_freeze([s[:8] for s in shots], meta["cam"])
        ensure(plan.payload == trial["frozen"].encode("utf8")
               and notes == proposal["trace"], "changed_geometry_or_boundaries")
    return candidate


def run(label, seal):
    ensure("movie_stage" not in sys.modules and sys.dont_write_bytecode, "wrong_scope")
    seq.room()
    base = output(label)
    src = path(base, "counterfactual.json")
    data = frozen(src, seal)
    unchanged(data["versions"])
    ensure(data["versions"].items() >= seq.versions().items(), "incomplete_bindings")
    baseline, scan, meta = seq.authorized(data["ordinary"], data["ordinary_sha"])
    shots, evidence = seq.reference.prepare(scan, meta)
    candidate = validate_pair(data, baseline, scan, meta, shots, evidence)
    del shots
    ensure(not path(base, "quality.json").exists() and digest(src) == seal, "modified_or_scored")
    check = path(output(data["ordinary"]), "geometry.json")
    ensure(digest(check) == data["ordinary_sha"], "changed_baseline")
    seq.room()
    from movie_stage import private_plan
    owner = private_plan(scan["suite"], meta["source"])
    reports = [judge.metrics(item, scan, owner) for item in (baseline, candidate)]
    ensure(reports[0]["selection"] == reports[1]["selection"], "different_stops")
    result = dict(prediction=seal, reference=data["ordinary_sha"], source=meta["source"],
                  selection=reports[0]["selection"], publication=False, synthetic=True,
                  limit_pct=judge.LIMIT, peak_mib=seq.room())
    for name, item in zip(("ordinary", "extra"), reports, strict=True):
        result[name] = {k: item["joint"][k] for k in ("shape", "linked")}
        linked = result[name]["linked"]
        print(name.upper(), linked["geometry"], linked["screen"],
              linked["all_five"], linked["including_motion"])
    unchanged(data["versions"])
    ensure(digest(src) == seal and digest(check) == data["ordinary_sha"], "changed_pair")
    sig = save(base, "quality.json", result)
    print("COMPARE", label, sig)


if __name__ == "__main__":
    ap = ArgumentParser()
    ap.add_argument("label")
    ap.add_argument("seal")
    run(**vars(ap.parse_args()))
