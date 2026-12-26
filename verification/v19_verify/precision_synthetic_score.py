"""Independent post-seal geometric scoring. Regenerate each sensor hash exactly."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
from pathlib import Path

import dev_roll as d
from field_terminal_score import metric
from geometry_v11 import measure
from precision_synthetic import DIRECT, identity, matrix, scenes


def score(scene, proposal):
    if scene.form == "empty":
        return dict(false="dims" in proposal)
    if "dims" not in proposal:
        return dict(reason=proposal["reason"], pass_sides=False, pass_all=False)
    check = measure.geometry(proposal["dims"], proposal["corners"], scenes.CAM, proposal["xyz"])
    d.require(proposal["accuracy_verified"] is False and
              all(d.np.allclose(check[k], proposal[k]) for k in check), "invalid shape")
    actual = dict(zip(("L_mm", "W_mm", "H_mm"), scene.dims, strict=True),
                  dist_tier_mm=scene.distance, dist_true_mm=scene.distance)
    result = metric(actual, check)
    result["pass_sides"] = max(result["rel_pct"][:3]) < result["limit_pct"]
    return result


def summary(records, method):
    real = [r[method] for r in records]
    misses = Counter(r["reason"] for r in real if "reason" in r)
    errors = [r["rel_pct"] for r in real if "rel_pct" in r]
    quant = d.np.round(d.np.percentile(errors, [50, 90], axis=0), 3).tolist() if errors else [[], []]
    return dict(n=len(real), outputs=len(errors), missed=dict(misses),
                sides=sum(r["pass_sides"] for r in real), all5=sum(r["pass_all"] for r in real),
                median=quant[0], p90=quant[1],
                worst_side=d.summary([max(e[:3]) for e in errors]))


def compare(data, baseline, large):
    """The solver never sees a predecessor. Match sealed inputs after inference."""
    original = d.read(baseline)
    d.require(original.get("type") == "analytic_predictions" and
              not original.get("compact") and bool(original.get("large")) == large and
              original["simulated_q6"] and not original["board"] and not original["blind"] and
              data.keys() == original["rows"].keys(), "not a matched control")
    changes = []
    for key, row in original["rows"].items():
        first = row["auto"]
        if first.get("reason") == "missing_views" and row["trace"].get("floor_observed"):
            if "dims" in data[key]["auto"]:
                changes.append(key)
            continue
        for method in DIRECT:
            old, new = row[method], data[key][method]
            d.require(old.get("reason") == new.get("reason") and
                      all(d.np.allclose(old.get(k, []), new.get(k, []), atol=1.e-6, rtol=1.e-8)
                          for k in ("dims", "corners", "xyz")), "changed baseline decision")
    return dict(baseline_hash=sha256(d.path(baseline).read_bytes()).hexdigest(), recovered=changes)


def main(name, baseline):
    predictions = d.read(name)
    d.require(predictions.get("type") == "analytic_predictions" and
              predictions["simulated_q6"] and not predictions["board"] and not predictions["blind"]
              and tuple(predictions["methods"]) == DIRECT, "not the synthetic roll")
    compact, large = predictions.get("compact", False), predictions.get("large", False)
    d.require(bool(baseline) == compact, "compact trial requires a matched baseline")
    d.require(predictions["source"] == identity(compact), "solver or generator changed")
    data = predictions["rows"]
    paired = compare(data, baseline, large) if compact else {}
    rows = {}
    for item in matrix(large):
        digest = d.digest(tuple(scenes.frames(item)))
        d.require(digest in data and digest not in rows, "unknown or duplicated input")
        checks = {m: score(item, data[digest][m]) for m in DIRECT}
        rows[digest] = dict(checks, distance=item.distance, angle=item.angle,
                            form=item.form, material=item.material)
    d.require(data.keys() == rows.keys() and len(rows) == (18 if large else 36),
              "inconsistent scene count")
    measured = [r for r in rows.values() if r["form"] != "empty"]
    empty = [r for r in rows.values() if r["form"] == "empty"]
    groups = {"all": measured}
    for key in ("distance", "angle", "form", "material"):
        for value in sorted({r[key] for r in measured}):
            groups[key+"_"+str(value)] = [r for r in measured if r[key] == value]
    results = {}
    for m in DIRECT:
        false = sum(r[m]["false"] for r in empty)
        results[m] = dict(empty=len(empty), false=false,
                          **{key: summary(part, m) for key, part in groups.items()})
        print(m, "false", false, "of", len(empty), results[m]["all"])
        print(m, "output/sides/all5", {
            key: [results[m][key][v] for v in ("outputs", "sides", "all5")] for key in groups})
    d.require(predictions["source"] == identity(compact), "mixed solver sources")
    d.save("precision_sim_scores", dict(type="analytic_scores", rows=rows, results=results,
           source=sha256(d.path(name).read_bytes()).hexdigest(),
           scorer=sha256(Path(__file__).read_bytes()).hexdigest(),
           paired=paired, compact=compact, large=large,
           simulated_q6=True, board=False, blind=False, accuracy_verified=False))
    d.require(not any(v["false"] for v in results.values()), "false empty-scene model")


if __name__ == "__main__":
    parser = ArgumentParser()
    parser.add_argument("name")
    parser.add_argument("--baseline", help="sealed nominal prediction filename for --compact")
    args = parser.parse_args()
    main(args.name, args.baseline)
