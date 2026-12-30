"""Only import the official scorer after verifying the sealed prediction."""
import argparse
from pathlib import Path
import sys

from _serial import room, start
if __name__ == "__main__":
    start()

from contract import ARMS, FIRST, KIND, compare, decisions, need, verify_row
from predict_flex import d, destination, prior, read, registry, tr, ungraded, version


def check(key, digest):
    room()
    need(sys.flags.no_user_site and sys.dont_write_bytecode and ungraded()
         and d.np.__version__ == "1.26.4" and d.cv2.getNumThreads() == 1, "isolated_grading")
    root = destination(key)
    need(not (root/"summary.json").exists() and not (root/"summary.sha256").exists(),
         "existing_summary")
    packet = read(root/"predictions.json", digest)
    need(packet["kind"] == KIND and packet["development_only"] is True
         and packet["prior"] == FIRST and packet["arms"] == list(ARMS)
         and packet["numpy"] == "2.0.2" and packet["sources"] == version()
         and packet["publishable"] is packet["blind"] is packet["board"] is False
         and packet["exposures"] == 216, "different_protocol")
    reference, cam = prior()
    records = packet["rows"]
    need(set(records) == set(reference) and len(records) == 27 and packet["camera"] == cam,
         "different_inputs")
    for uid, record in records.items():
        need(record["refine"] == reference[uid], "different_baseline")
        verify_row(record)
        for arm in ARMS:
            tr.shape(record[arm], cam)
    need(packet["decision"] == decisions(records) and ungraded()
         and registry.sha(root/"predictions.json") == digest, "invalid_decisions")
    return packet


def score(key, digest):
    doc = check(key, digest)
    import grade
    need(Path(grade.__file__).resolve() == d.DRIVER/"grade.py", "unexpected_grader")
    scored = grade.evaluate(doc["rows"], ARMS)
    from field_terminal_score import LIMITS
    need([sum(r["role"] == s for r in scored) for s in ("measured", "earlier", "empty")]
         == [10, 11, 6], "wrong_denominator")
    report = {k: compare(scored, "refine", k, LIMITS) for k in ARMS}
    paired = compare(scored, "flat_policy", "flex_policy", LIMITS)
    both = [r for r in scored if r["role"] != "empty"
            and "rel_pct" in r["plane"] and "rel_pct" in r["flex"]]
    matched = compare(both, "plane", "flex", LIMITS)
    for key_arm, metrics in report.items():
        print(key_arm, "models/sides/tight/four/range/five/false", metrics["models"],
              metrics["sides"]["passes"], metrics["tight"], metrics["four"]["passes"],
              metrics["range"]["passes"], metrics["five"]["passes"], metrics["false"])
    print("flat_to_flex", {k: (paired[k]["gain"], paired[k]["loss"])
                           for k in ("sides", "four", "range", "five")},
          "both_accepted", len(both))
    target = destination(key)
    need(doc == read(target/"predictions.json", digest) and doc["sources"] == version(),
         "mutated_prediction")
    registry.write(target/"summary.json", dict(kind=KIND, prediction=digest, report=report,
                   policy_delta=paired, both_accepted=matched, decision=doc["decision"],
                   prediction_peak=doc["peak"], score_peak=room(), development_only=True,
                   publishable=False, board=False, blind=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("key")
    parser.add_argument("digest")
    args = parser.parse_args()
    score(args.key, args.digest)
