"""Independent post-seal E97 grader. Only aggregate results leave the process."""
import sys
if __name__ == "__main__":
    import site
    # Multiple installations are intentional. Load the grading NumPy first.
    if not sys.flags.no_user_site or not sys.dont_write_bytecode:
        raise SystemExit("run using -s -B")
    from pathlib import Path
    base = Path(__file__).resolve().parents[1]
    sys.path.insert(0, str(base))
    from rim_accelerate import budget
    budget.LIMIT = 224*budget.MIB
    budget.reserve()
    sys.path.append(site.getusersitepackages())

import trial as t
from trial import need, np
from score_center import compare


def verify(key, digest):
    t.room(initial=True)
    need(t.ungraded() and np.__version__ == "1.26.4", "independent_grader")
    doc = t.read(t.path(key)/"prediction.json", digest)
    need(doc["scheme"] == t.SCHEME and doc["arms"] == list(t.ARMS)
         and doc["prior"] == t.PRIOR and doc["sources"] == t.files()
         and doc["grid_sha"] == t.grid_rays.GRID_SHA and doc["numpy"] == "2.0.2"
         and doc["development_only"] is True and doc["exposures"] == 216
         and doc["publishable"] is doc["board"] is doc["blind"] is doc["latency_verified"] is False,
         "wrong_prediction")
    old, cam = t.reference()
    need(set(old) == set(doc["rows"]) and len(old) == 27, "cohort")
    for k, row in doc["rows"].items():
        need(old[k] == row["refine"], "changed_refine")
        for key_ in t.ARMS:
            t.tr.shape(row[key_], cam)
        diag = row["diagnostic"]
        paired = diag["outcome"] == "paired"
        need((not paired or "dims" in old[k] and diag["count"] > 0 and diag["edges"] > 0)
             and ("dims" not in old[k]) == (diag["outcome"] == "no_anchor"), "different_support")
        for arm, dest in (("corrected", "carry"), ("reverse", "reverse_carry")):
            ok = diag.get(dest) == "verified"
            need(("dims" in row[arm]) == paired and (not ok or paired)
                 and row[dest] == (row[arm] if ok else old[k]), "incorrect_fallback")
    need(t.ungraded(), "early_grading")
    return doc


def run(key, digest):
    doc = verify(key, digest)
    import grade
    need(t.Path(grade.__file__).resolve() == t.d.DRIVER/"grade.py", "unexpected_grader")
    records = grade.evaluate(doc["rows"], t.ARMS)
    from field_terminal_score import LIMITS
    report = {k: compare(records, k, LIMITS) for k in t.ARMS}
    for arm, r in report.items():
        print(arm, r["models"], *(r[m]["passes"] for m in ("sides","four","range","five")),
              "empty", r["false"], "med", *(r[m]["matched_med_pct"][-1:] for m in ("sides","range")))
    diags = [r["diagnostic"] for r in doc["rows"].values() if r["diagnostic"]["outcome"]=="paired"]
    stats = {name:t.d.summary([r[name] for r in diags]) for name in
             ("median_px","abs_p95_px","vertical_p95_px","stroke_p95_px")}
    print("p50,p90,p95,max",stats)
    need(t.files() == doc["sources"] and t.read(t.path(key)/"prediction.json", digest) == doc,
         "binding_changed")
    t.save(t.path(key)/"summary.json", dict(scores=report, observations=stats, peak=t.room(),
           prediction=digest, development_only=True, publishable=False, protocol=t.SCHEME))


if __name__ == "__main__":
    run(*sys.argv[1:])
