"""Post-seal development grading. Never import this from a solver or station."""
import argparse
from hashlib import sha256
from pathlib import Path

from dev_roll import np, path, read, require, save, version
from geometry_v11 import measure


TIGHT = {500: .8, 1000: 1.2, 2000: 1.5, 3000: 2.}


def evaluate(rows, methods):
    from joint_score import sealed, lab, history
    from studio_archive import station
    initial, early, gauges, sizes, empty, _ = sealed(history.JOINT_PRED, archived_e97=True)
    camera = station()[1]
    keys = {v["sensor_sha256"]: k for k, v in initial.items()}
    require(len(keys) == len(rows) == 27 and set(keys) == set(rows), "wrong exposures")
    records = []
    for digest, block in rows.items():
        key = keys[digest]
        if key in empty:
            role, tier = "empty", None
        elif key in early:
            tier, obj, _ = early[key]["key"]
            role = "earlier"
        else:
            role, tier = "measured", int(gauges[key]["dist_tier_mm"])
        row = dict(source=digest, role=role, tier=tier)
        for method in methods:
            model = block[method]
            if "dims" in model:
                shape = measure.geometry(model["dims"], model["corners"], camera, model["xyz"])
                require(model["accuracy_verified"] is False and "reason" not in model and
                        all(np.allclose(shape[k], model[k]) for k in shape), "invalid shape")
            else:
                require(bool(model.get("reason")), "no decision")
            if role == "empty":
                result = dict(false="dims" in model)
            elif role == "earlier":
                result = lab.dimensional(tier, sizes[obj], model)
            else:
                result = lab.score_item(gauges[key], model)
            if role != "empty":
                # The legacy five-metric grader returns just a reason on a
                # refusal. Count it as a failure, including in the tier totals.
                if "reason" in model:
                    require("rel_pct" not in result, "refused result has an estimate")
                    result["pass_sides"] = False
                    if role == "measured":
                        result["pass_all"] = False
                err = result.get("rel_pct", [float("inf")])
                result["tight"] = max(err[:3]) < TIGHT[tier]
            row[method] = result
        records.append(row)
    require([sum(s["role"] == name for s in records)
             for name in ("measured", "earlier", "empty")] == [10, 11, 6], "wrong split")
    return records


def report(records, methods, *, details=False):
    results = {}
    for method in methods:
        false = sum(s[method]["false"] for s in records if s["role"] == "empty")
        group = dict(false=false)
        for name in ("measured", "earlier"):
            rows = [s for s in records if s["role"] == name]
            if details:
                for rec in sorted(rows, key=lambda x: x["tier"]):
                    data = rec[method]
                    print(rec["source"][:6], rec["tier"], method,
                          np.round(data["signed_pct"], 2) if "signed_pct" in data else data["reason"])
            valid = [s[method]["rel_pct"] for s in rows if "rel_pct" in s[method]]
            quant = (np.round(np.percentile(valid, [50, 90], axis=0), 4).tolist()
                     if valid else [[], []])
            info = dict(n=len(rows), outputs=len(valid),
                        sides=sum(bool(s[method]["pass_sides"]) for s in rows),
                        tight=sum(bool(s[method]["tight"]) for s in rows),
                        all5=(sum(bool(s[method].get("pass_all")) for s in rows)
                              if name == "measured" else None),
                        median=quant[0], p90=quant[1])
            info["tier_n_pass"] = {str(t): [sum(r["tier"] == t for r in rows),
                                            sum(bool(r[method]["pass_sides"]) for r in rows
                                                if r["tier"] == t)] for t in TIGHT}
            group[name] = info
            print(method, name, info["outputs"], info["sides"], info["tight"], info["all5"],
                  "median", np.round(info["median"], 2), "p90", np.round(info["p90"], 2),
                  "false", false)
        results[method] = group
    return results


def main(args):
    pack = read(args.seal)
    require(pack["type"] == "dev_prediction" and pack["source"] == version(Path(__file__).with_name("fit.py")),
            "not the sealed version")
    rows = evaluate(pack["rows"], pack["methods"])
    scores = report(rows, pack["methods"], details=args.details)
    save("grades", dict(type="development_grade", source=sha256(path(args.seal).read_bytes()).hexdigest(),
                        grader=sha256(Path(__file__).read_bytes()).hexdigest(),
                        summary=scores, rows=rows, blind=False, board=False))
    require(not any(x["false"] for x in scores.values()), "false model in empty scene")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("seal")
    parser.add_argument("--details", action="store_true")
    main(parser.parse_args())
