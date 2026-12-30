"""Standalone verification, then the existing E97 scorer. Aggregate output only."""
from argparse import ArgumentParser
from pathlib import Path
import sys

from resources_e97 import room, start
if __name__ == "__main__":
    start()

from experiment import (ARMS, PRIOR, PROTOCOL, checked_stage, d, destination, need,
                        np, read, reference, save, sources, tr, ungraded)


def verify(key, digest):
    room(inside=True)
    need(sys.flags.no_user_site and sys.dont_write_bytecode and ungraded()
         and np.__version__ == "1.26.4", "isolated_score_required")
    doc = read(destination(key) / "predictions.json", digest)
    need(doc["sources"] == sources() and doc["prior"] == PRIOR and doc["exposures"] == 216
         and doc["protocol"] == PROTOCOL and doc["numpy"] == "2.0.2"
         and doc["arms"] == list(ARMS) and doc["development_only"] is True
         and doc["publishable"] is doc["board"] is doc["blind"] is False, "wrong_prediction")
    old, cam = reference()
    staged = checked_stage(destination(key), doc["stage_digest"], doc["sources"], old)
    rows = doc["rows"]
    need(len(rows) == 27 and set(old) == set(rows), "wrong_cohort")
    for uid, row in rows.items():
        need(row["refine"] == old[uid] and row["diagnostic"] == staged[uid]["diagnostic"],
             "different_refine_or_rig")
        for arm in ARMS:
            tr.shape(row[arm], cam)
        if "dims" in row["probe"]:
            need("dims" in old[uid] and staged[uid]["params"] is not None, "missing_anchor")
        if "dims" in row["verified"]:
            need(row["verified"] == row["probe"], "unrelated_model")
        supported = "dims" in row["verified"] and row["diagnostic"].get("verdict") == "supported"
        need(("dims" in row["supported"]) == supported and
             (not supported or row["supported"] == row["verified"]) and
             row["carry"] == (row["verified"] if supported else row["refine"]), "wrong_fallback")
    need(ungraded(), "score_imported_early")
    return doc


def compare(scored, name, limits):
    boxes = [r for r in scored if r["role"] != "empty"]
    measured = [r for r in boxes if r["role"] == "measured"]
    need((len(scored), len(boxes), len(measured)) == (27, 21, 10), "denominator")
    ok = [r for r in boxes if "rel_pct" in r[name]]
    out = dict(models=len(ok), false=sum(r[name]["false"] for r in scored if r["role"] == "empty"),
               tight=sum(r[name]["tight"] for r in boxes))
    for mode, subset, select in (("sides", boxes, slice(0, 3)), ("four", boxes, slice(0, 4)),
                                  ("range", measured, slice(4, 5)), ("five", measured, slice(0, 5))):
        vals = np.array([[max(row[key]["rel_pct"][select]) if "rel_pct" in row[key] else np.inf
                          for key in ("refine", name)] for row in subset])
        limits_here = np.array([limits[r["tier"]] for r in subset])
        a, b = (vals < limits_here[:, None]).T
        common = vals[np.isfinite(vals).all(axis=1)]
        pair = np.round(np.median(common, axis=0), 4).tolist() if len(common) else []
        out[mode] = dict(passes=int(b.sum()), gain=int((b & ~a).sum()), loss=int((a & ~b).sum()),
                         matched=len(common), matched_med_pct=pair,
                         better=int((common[:, 1] < common[:, 0]).sum()),
                         worse=int((common[:, 1] > common[:, 0]).sum()))
    need(out["sides"]["passes"] == sum(r[name]["pass_sides"] for r in boxes)
         and out["five"]["passes"] == sum(r[name]["pass_all"] for r in measured),
         "grader_mismatch")
    return out


def run(key, digest):
    doc = verify(key, digest)
    import grade
    need(Path(grade.__file__).resolve() == d.DRIVER / "grade.py", "unexpected_grader")
    scored = grade.evaluate(doc["rows"], ARMS)
    from field_terminal_score import LIMITS
    report = {k: compare(scored, k, LIMITS) for k in ARMS}
    for name, a in report.items():
        print(name, a["models"], *(a[m]["passes"] for m in ("sides", "four", "range", "five")),
              "empty", a["false"], "paired medians", a["sides"]["matched_med_pct"],
              a["range"]["matched_med_pct"])
    target = destination(key)
    need(read(target / "predictions.json", digest) == doc
         and doc["sources"] == sources(), "changed_binding")
    peak = room(inside=True)
    print("memory", peak)
    save(target / "summary.json", dict(prediction=digest, scores=report, peak=peak,
                                      protocol=PROTOCOL, publishable=False, development_only=True))


if __name__ == "__main__":
    parser = ArgumentParser()
    parser.add_argument("key")
    parser.add_argument("digest")
    args = parser.parse_args()
    run(args.key, args.digest)
