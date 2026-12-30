"""Separate grade for a diagnostic scale correction on synthetic development."""

from argparse import ArgumentParser
from pathlib import Path
import sys

import trial_floor as driver
from trial_floor import frozen, path, output, ensure, unchanged, save
from ledger import digest
from geometry_v11.v20 import hd, floor_anchor
import judge


def grade(label, seal):
    ensure("movie_stage" not in sys.modules and sys.dont_write_bytecode, "not_isolated")
    root = output(label)
    file = path(root, "prediction.json")
    ensure(not path(root, "quality.json").exists(), "already_graded")
    result = frozen(file, seal)
    unchanged(result["versions"])
    ensure(result["versions"].items() >= driver.sources().items(), "missing_sources")
    doc, ref, scan, meta = driver.provenance(result["parent"], result["sha"])
    ensure(
        result["source"] == meta["source"]
        and not result["physical"]
        and result["synthetic"]
        and not result["publication"]
        and not result["blind"],
        "wrong_suite",
    )
    fit = driver.observe(doc, ref, scan, meta)
    ensure(
        fit.plan.payload.decode() == result["plan"]
        and fit.scale == result["scale"]
        and fit.reason == result["reason"]
        and fit.proposed is result["proposed"]
        and hd._plain(fit.audit) == result["audit"],
        "changed_trial",
    )
    check = floor_anchor.review(
        fit, list(driver.final_three(scan, meta)), independent=True
    )
    ensure(hd._plain(check) == result["review"], "changed_verdict")
    ensure(
        hd._plain(check["original"]) == doc["arms"]["rescue"]["review"], "wrong_base"
    )
    if check["used"]:
        ensure(
            fit.proposed
            and check["candidate"]["accepted"]
            and check["original"]["accepted"]
            and check["selected"] == fit.plan.digest,
            "unauthorized_scale",
        )
    else:
        ensure(check["selected"] == fit.original.digest, "no_unchanged_control")
    ensure("movie_stage" not in sys.modules and digest(file) == seal, "changed_files")
    from movie_stage import private_plan

    owner = private_plan(scan["suite"], meta["source"])
    shared, labels = judge.windows(scan, owner["frames"])
    ensure(shared["all_three"] and len(labels) == 3, "not_all_stops")
    out = dict(
        prediction=seal,
        source=meta["source"],
        used=check["used"],
        scale=check["scale"],
        synthetic=True,
        publication=False,
        keys=judge.KEYS,
        limit=judge.LIMIT,
    )
    for name in ("original", "candidate"):
        if check.get(name) is None:
            continue
        row = check[name]
        views = row.get("views", [])
        ensure(not row["accepted"] or len(views) == 3, "incomplete_fit")
        measures = (
            [judge.measure(a, b) for a, b in zip(views, labels)]
            if row["accepted"]
            else []
        )
        out[name] = dict(
            reason=row["reason"],
            views=measures,
            five=bool(measures and all(a["five"] for a in measures)),
        )
        print(name, out[name]["five"], [x["errors_pct"] for x in measures])
    unchanged(result["versions"])
    ensure(digest(file) == seal, "changed_prediction")
    print("QUALITY", label, save(root, "quality.json", out))


if __name__ == "__main__":
    parser = ArgumentParser()
    parser.add_argument("label")
    parser.add_argument("seal")
    grade(**vars(parser.parse_args()))
