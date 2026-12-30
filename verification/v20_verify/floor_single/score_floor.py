"""Separate private E97 grading after receipt and complete geometric checks."""
import argparse
import json
from pathlib import Path
import sys

from single_runtime import room, start
if __name__ == "__main__":
    start()

from floor_record import ARMS, FIRST, KIND, decisions, need, outcomes, verify
from predict_floor import d, destination, prior, read, registry, tr, ungraded, version


def check(key, digest):
    room()
    need(sys.dont_write_bytecode and sys.flags.no_user_site and ungraded()
         and d.np.__version__ == "1.26.4" and d.cv2.getNumThreads() == 1, "isolated_grading")
    root = destination(key)
    need(not (root/"summary.json").exists() and not (root/"summary.sha256").exists(),
         "existing_summary")
    doc = read(root/"predictions.json", digest)
    need(doc["kind"] == KIND and doc["development_only"] is True
         and doc["prior"] == FIRST and doc["arms"] == list(ARMS)
         and doc["numpy"] == "2.0.2" and doc["sources"] == version()
         and doc["publishable"] is doc["blind"] is doc["board"] is False
         and doc["exposures"] == 216, "different_protocol")
    reference, cam = prior()
    records = doc["rows"]
    need(len(records) == 27 and set(records) == set(reference) and cam == doc["camera"],
         "wrong_cohort")
    for uid, item in records.items():
        need(item["refine"] == reference[uid], "changed_refine")
        verify(item, cam)
        for arm in ARMS:
            tr.shape(item[arm], cam)
    need(ungraded() and decisions(records) == doc["decision"]
         and registry.sha(root/"predictions.json") == digest, "invalid_decisions")
    return doc


def score(key, digest):
    doc = check(key, digest)
    import grade
    need(Path(grade.__file__).resolve() == d.DRIVER/"grade.py", "unexpected_grader")
    scored = grade.evaluate(doc["rows"], ARMS)
    from field_terminal_score import LIMITS
    need([sum(r["role"] == tag for r in scored) for tag in ("measured", "earlier", "empty")]
         == [10, 11, 6], "wrong_denominator")
    report = {m: outcomes(scored, "refine", m, LIMITS) for m in ARMS}
    policy_delta = outcomes(scored, "contact_policy", "photo_policy", LIMITS)
    paired = [r for r in scored if r["role"] != "empty"
              and "rel_pct" in r["contact"] and "rel_pct" in r["photo"]]
    common = outcomes(paired, "contact", "photo", LIMITS)
    for arm, r in report.items():
        print(arm, "models/sides/tight/four/range/five/false", r["models"], r["sides"]["passes"],
              r["tight"], r["four"]["passes"], r["range"]["passes"], r["five"]["passes"],
              "gain_loss", {m: (r[m]["gain"], r[m]["loss"])
                            for m in ("sides", "volume", "four", "range", "five")})
    print("both_accepted", len(paired), "contact_to_photo",
          {m: (common[m]["gain"], common[m]["loss"]) for m in ("sides", "four", "range", "five")})
    root = destination(key)
    need(doc == read(root/"predictions.json", digest) and doc["sources"] == version(),
         "mutated_prediction")
    summary = dict(kind=KIND, prediction=digest, report=report, policy_delta=policy_delta,
                   both_accepted=common, decision=doc["decision"], prediction_peak=doc["peak"],
                   score_peak=room(), development_only=True, publishable=False, blind=False,
                   board=False)
    need(len(json.dumps(summary, default=d.plain, allow_nan=False, separators=(",", ":")))
         <= 64*1024, "oversized_summary")
    registry.write(root/"summary.json", summary)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("key")
    parser.add_argument("digest")
    args = parser.parse_args()
    score(args.key, args.digest)
