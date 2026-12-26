"""Post-seal paired statistics. Never imported by inference."""
import argparse
from collections import Counter
from hashlib import sha256
from pathlib import Path
import re

import dev_roll as d
import shape_cap_run as experiment
import shape_score as grade

sha = experiment.common.sha


def report(rows, data):
    """Summarize uncertainty per supported wall, without pixel-count weighting."""
    result = {}
    for label in (None, *grade.BANDS):
        selected = [data[row["source"]] for row in rows
                    if row["role"] != "empty" and (label is None or label == row["tier"])]
        if not selected:
            continue
        attempted = [r for r in selected if r["audit"].get("attempted")]
        audits = [row["audit"] for row in selected]
        walls = [w for a in audits for w in a.get("native", {}).values() if "shared_px" in w]
        stats = dict(n=len(selected), attempted=len(attempted),
                     roof=dict(Counter(a.get("roof") or "unknown" for a in audits)),
                     installed=sum(a.get("installed", False) for a in audits),
                     veto=sum(a.get("veto", False) for a in audits),
                     outcomes=dict(Counter(r["diagnostic"].get("reason", "accepted") for r in attempted)),
                     n_walls=len(walls), n_with_noise=sum(any("shared_px" in w for w in
                     a.get("native", {}).values()) for a in audits),
                     extra_ms=d.summary([r["extra_ms"] for r in selected if "extra_ms" in r]),
                     attempted_ms=d.summary([r["extra_ms"] for r in attempted]))
        for key in ("temporal_px", "shared_px", "mean_bias_px", "persistent_floor_px"):
            stats[key] = d.summary([abs(w[key]) for w in walls])
        result[str(label or "all")] = stats
    return result


def main(name, control, scores):
    d.require(re.fullmatch(r"shape_cap_predictions_\d{8}_\d{6}_\d{6}\.json", name),
              "unexpected predictions")
    record = d.read(name)
    plan = experiment.checked(record["plan"])
    data, mode = record["rows"], plan["scope"]
    d.require(record["type"] == "shape_cap_predictions" and sha(record["plan"]) == record["plan_sha"]
              and record["scope"] == mode and len(data) == plan["n"]
              and all(record[k] is False for k in ("blind", "hardware", "accuracy_verified", "images"))
              and record["methods"] == plan["methods"] == list(grade.run.METHODS), "unverified solver")
    developer = mode == "development"
    d.require(bool(control) == developer and bool(scores) == developer, "unmatched control")
    grading = grade.real(data, control, scores) if developer else grade.rendered(data, mode)
    rows = []
    for key, role, tier, truth in grading:
        row = data[key]
        audit = row["audit"]
        installed = audit.get("installed", False)
        d.require(not installed or (audit.get("roof") == "unresolved" and "dims" in row["diagnostic"]
                  and "dims" in row["refine"] and "release" in audit), "unverified release")
        if audit.get("veto"):
            d.require("dims" not in row["admitted"], "missing signal veto")
        else:
            grade.matched(row["admitted"], row["diagnostic" if installed else "refine"])
        samples = {m:grade.item(row[m], role, tier, truth) for m in experiment.METHODS}
        rows.append(dict(role=role, tier=tier, source=key, installed=installed, **samples))
    summary = {m:grade.summarize(rows, m) for m in experiment.METHODS}
    paired = grade.compare(rows)
    noise = report(rows, data)
    print("endpoint audit", noise["all"])
    print("empty", [r["empty"] for r in summary.values()])
    d.require(experiment.checked(record["plan"]) == plan, "changed while scoring")
    graders = {p.name:sha256(p.read_bytes()).hexdigest() for p in (
               Path(__file__), Path(grade.__file__), Path(grade.__file__).with_name("shape_bound.py"))}
    d.save("shape_cap_scores", dict(type="shape_cap_post_seal", scope=mode, source=sha(name),
           plan_sha=record["plan_sha"], graders=graders, control=sha(control) if control else None,
           original_scores=sha(scores) if scores else None, noise=noise, paired=paired, summary=summary,
           rows=rows, deployable=False, hardware=False, blind=False))
    d.require(not any(v["empty"]["false"] for v in summary.values()), "false positive")


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("name")
    cli.add_argument("--control")
    cli.add_argument("--scores")
    main(**vars(cli.parse_args()))
