"""Independent score after a frozen shape_run. No archive access or retuning."""
import argparse
from collections import Counter
from hashlib import sha256
from pathlib import Path
import re

import dev_roll as d
import shape_run as run
from shape_bound import analyse, previous


BANDS = {500: 1., 1000: 1.5, 2000: 2., 3000: 3.}


def matched(current, archived):
    """A different control means a non-comparable roll, even if scores match."""
    d.require(("dims" in current) == ("dims" in archived) and
              current.get("reason") == archived.get("reason"), "decision drift")
    if "dims" in current:
        d.require(all(d.np.allclose(current[k], archived[k], atol=1.e-6, rtol=1.e-8)
                      for k in ("corners", "dims", "left", "right", "volume_cm3", "rig_range_mm")),
                  "changed control geometry")


def real(data, predict, scores):
    # Only the two earlier receipts enter this post-seal phase. No developer
    # labels or images have to be re-read from a collection folder.
    p, s = previous(predict, scores)
    d.require(set(p["rows"]) == set(data), "different archive")
    for old in s["rows"]:
        key, group = old["source"], old["role"]
        matched(data[key]["refine"], p["rows"][key]["refine"])
        target = old["refine"].get("truth")
        if target is None and group != "empty":
            # A missing-view control has neither a baseline measurement nor
            # the same seed needed to make an angular candidate.
            d.require(all("dims" not in data[key][m] for m in run.METHODS), "unknown reference")
        yield key, group, old["tier"], target


def rendered(data, mode):
    seen = set()
    for scene in run.scenes(mode):
        frames = tuple(run.synthetic.frames(scene))
        key = d.digest(frames)
        d.require(key in data and key not in seen, "mismatched render")
        seen.add(key)
        for name in run.METHODS:
            run.validate(data[key][name], run.synthetic.CAM)
        if scene.form == "empty":
            yield key, "empty", None, None
        else:
            target = [*scene.dims, float(d.np.prod(scene.dims)*.001), float(scene.distance)]
            yield key, "analytic", scene.distance, target
    d.require(seen == set(data), "incomplete analytic roll")


def item(box, role, tier, truth):
    if role == "empty":
        return dict(false="dims" in box)
    if "dims" not in box:
        return dict(sides=False, all5=False, reason=box["reason"])
    values = [*box["dims"], box["volume_cm3"]]
    if role != "earlier":
        values.append(box["rig_range_mm"])
    limit = BANDS[tier]
    d.require(truth and len(truth) == len(values) and box["accuracy_verified"] is False,
              "invalid measurement")
    errors = 100.*(d.np.array(values)/truth-1.)
    result = dict(signed_pct=errors, sides=bool(max(abs(errors[:3])) < limit))
    if role != "earlier":
        audit = analyse(values, truth, limit)
        result.update(all5=audit["actual_all"], angular_pct=audit["angular_vol_error_pct"],
                      cancellation=audit["cancelled_log_fraction"], scale_ceiling=audit["all_possible"])
    return result


def summarize(rows, method):
    result = {}
    for group in ("measured", "earlier", "analytic"):
        values = [row[method] for row in rows if row["role"] == group]
        if not values:
            continue
        valid = [x for x in values if "signed_pct" in x]
        err = [abs(x["signed_pct"]) for x in valid]
        quant = d.np.percentile(err, [50, 90], axis=0).round(4).tolist() if err else []
        info = dict(n=len(values), output=len(valid), sides=sum(x["sides"] for x in values),
                    p50_p90=quant, missing=dict(Counter(x["reason"] for x in values if "reason" in x)))
        if group != "earlier":
            info.update(all5=sum(x["all5"] for x in values),
                        oracle_ceiling=sum(x["scale_ceiling"] for x in valid),
                        angular_p50_p90_p95_max=d.summary([abs(x["angular_pct"]) for x in valid]))
        for tier in BANDS:
            subset = [row[method] for row in rows if row["role"] == group and row["tier"] == tier]
            info[str(tier)] = dict(n=len(subset), output=sum("signed_pct" in x for x in subset),
                                   sides=sum(x["sides"] for x in subset),
                                   all5=None if group == "earlier" else sum(x["all5"] for x in subset))
        result[group] = info
        print(method, group, info["output"], "/", info["n"], "sides", info["sides"],
              "all5", info.get("all5"), "p50/90", quant, "refusals", info["missing"])
    empty = [row[method] for row in rows if row["role"] == "empty"]
    result["empty"] = dict(n=len(empty), false=sum(x["false"] for x in empty))
    return result


def compare(rows):
    common = [r for r in rows if r["role"] != "empty" and
              all("signed_pct" in r[m] for m in ("refine", "admitted"))]
    scores = {}
    for group in ("measured", "earlier", "analytic"):
        valid = [row for row in common if row["role"] == group]
        if not valid:
            continue
        delta = dict(n=len(valid))
        for metric in (("sides",) if group == "earlier" else ("sides", "all5")):
            a, b = (sum(row[method][metric] for row in valid) for method in ("refine", "admitted"))
            same = sum(row["refine"][metric] and row["admitted"][metric] for row in valid)
            delta[metric] = dict(retained=same, lost=a-same, gained=b-same)
        for name in ("refine", "admitted"):
            delta[name] = d.np.percentile([abs(r[name]["signed_pct"]) for r in valid],
                                         [50, 90], axis=0).round(4).tolist()
        scores[group] = delta
        print("paired only", group, delta)
    return scores


def main(name, control=None, scores=None):
    d.require(re.fullmatch(r"shape_predictions_\d{8}_\d{6}_\d{6}\.json", name), "wrong predictions")
    record = d.read(name)
    plan = run.checked(record["plan"])
    data, mode = record["rows"], plan["scope"]
    d.require(record["type"] == "shape_predictions" and run.sha(record["plan"]) == record["plan_sha"]
              and record["scope"] == mode and len(data) == plan["n"]
              and all(record[k] is False for k in ("blind", "hardware", "accuracy_verified", "images"))
              and record["methods"] == plan["methods"], "unverified solver")
    developer = mode == "development"
    d.require(bool(control) == developer and bool(scores) == developer, "unmatched control")
    grading = real(data, control, scores) if developer else rendered(data, mode)
    rows = []
    for key, role, tier, truth in grading:
        samples = {method:item(data[key][method], role, tier, truth) for method in run.METHODS}
        rows.append(dict(role=role, tier=tier, source=key, **samples))
    summary = {m:summarize(rows, m) for m in run.METHODS}
    paired = compare(rows)
    print("empty", [r["empty"] for r in summary.values()])
    d.require(run.checked(record["plan"]) == plan, "changed while scoring")
    d.save("shape_scores", dict(type="shape_post_seal", scope=mode, source=run.sha(name),
           plan_sha=record["plan_sha"], grader=sha256(Path(__file__).read_bytes()).hexdigest(),
           audit=sha256(Path(__file__).with_name("shape_bound.py").read_bytes()).hexdigest(),
           control=run.sha(control) if control else None, original_scores=run.sha(scores) if scores else None,
           paired=paired, summary=summary, rows=rows, deployable=False, hardware=False, blind=False))
    d.require(not any(v["empty"]["false"] for v in summary.values()), "false positive")


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("name")
    cli.add_argument("--control")
    cli.add_argument("--scores")
    main(**vars(cli.parse_args()))
