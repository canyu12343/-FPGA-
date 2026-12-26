"""Matched changes across a sealed analytic run. No estimator imports."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
from pathlib import Path

import metric_runtime
if __name__ == "__main__":
    metric_runtime.single_worker()

import dev_roll as d


def matched(records, a, b):
    """Each physical trial counts once, regardless of how many poses succeed."""
    metrics = {}
    for criterion in ("output", "pass_sides", "pass_all"):
        def good(row):
            return "rel_pct" in row if criterion == "output" else bool(row[criterion])
        delta = Counter((good(r[a]), good(r[b])) for r in records)
        metrics[criterion] = dict(retain=delta[True, True], gain=delta[False, True],
                                  loss=delta[True, False], neither=delta[False, False])
    return metrics


def inspect(prediction, score):
    first, after = d.read(prediction), d.read(score)
    d.require(first["type"] == "metric_turn_prediction" and after["type"] == "metric_turn_scores",
              "wrong experiment")
    d.require(all(r["development_only"] and r["analytic"] and
                  not (r["accuracy_verified"] or r["blind"] or r["board"])
                  for r in (first, after)), "not analytic")
    d.require(after["source"] == sha256(d.path(prediction).read_bytes()).hexdigest() and
              after["rows"].keys() == first["rows"].keys(), "different simulated scenes")
    records = [r for r in after["rows"].values() if r["form"] != "empty"]
    empty = sum(r["form"] == "empty" for r in after["rows"].values())
    d.require(len(records) == 20 and empty == 4, "unexpected trial count")
    for key, r in first["rows"].items():
        target = "pivot" if r["front"].get("reason") == "missing_views" else "front"
        d.require(r["assisted"] == r[target], "unplanned combination")
        for m in first["methods"]:
            d.require(("dims" in r[m]) == bool(after["rows"][key][m].get("false") or
                      "rel_pct" in after["rows"][key][m]), "mismatched outcome")
    comparisons = {}
    for source, target in (("front", "inclined"), ("front", "assisted"),
                           ("turn_pair", "pivot"), ("pivot", "coupled"),
                           ("peak", "coupled_peak"), ("inclined", "assisted")):
        results = matched(records, source, target)
        comparisons[f"{source}_to_{target}"] = results
        print(source, target, results["pass_all"])
    counts = {}
    for face in ("front", "side"):
        for route in ("panel", "pivot", "peak"):
            decisions = Counter()
            for token, value in after["rows"].items():
                if value["form"] == "empty":
                    continue
                details = first["rows"][token]["details"][face]
                if "region" in details:
                    event = details["region"]
                elif route == "peak":
                    event = details[route].get("veto", "ok")
                else:
                    event = details.get(route, "ok")
                decisions[event] += 1
            counts[f"{face}_{route}"] = dict(decisions)
            print(face, route, counts[f"{face}_{route}"])
    d.save("metric_turn_comparison", dict(type="metric_turn_comparison", development_only=True,
           analytic=True, accuracy_verified=False, blind=False, board=False, comparisons=comparisons,
           observed=counts, source=sha256(Path(__file__).read_bytes()).hexdigest(),
           score=sha256(d.path(score).read_bytes()).hexdigest(), prediction=after["source"]))


if __name__ == "__main__":
    parser = ArgumentParser()
    parser.add_argument("prediction")
    parser.add_argument("score")
    inspect(**vars(parser.parse_args()))
