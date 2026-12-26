"""Post-seal necessity test for a pure multiplicative calibration error.

Only the signed errors of already scored development cases are consumed.
No estimated scale gets persisted or exposed to a measurement algorithm.
"""
from argparse import ArgumentParser
from hashlib import sha256
from math import log1p
from pathlib import Path

import metric_runtime
if __name__ == "__main__":
    metric_runtime.single_worker()

import dev_roll as d


def overlap(signed_pct, tolerance_pct):
    """Positive log-gap means no single scale can satisfy all terms."""
    indices = (1., 1., 1., 3., 1.)
    d.require(1 <= len(signed_pct) <= len(indices), "wrong number of metrics")
    d.require(0. < tolerance_pct < 100., "invalid tolerance")
    t = tolerance_pct/100.
    lower = []
    upper = []
    for error, degree in zip(signed_pct, indices):
        d.require(error > -100., "nonpositive quantity")
        bias = log1p(error/100.)
        lower.append((log1p(-t)-bias)/degree)
        upper.append((log1p(t)-bias)/degree)
    return max(lower) < min(upper)-1.e-13


def diagnose(rows, method):
    counts = dict(n=len(rows), outputs=0, axes=0, shape=0, all5=0, pass_all=0)
    for row in rows:
        evaluation = row[method]
        if "rel_pct" not in evaluation:
            d.require("reason" in evaluation, "missing outcome")
            continue
        e = [100.*(v/r-1.) for v, r in zip(evaluation["estimate"], evaluation["truth"],
                                            strict=True)]
        t = evaluation["limit_pct"]
        d.require(all(abs(abs(v)-x) < 1.e-6 for v, x in zip(e, evaluation["rel_pct"], strict=True)),
                  "inconsistent relative errors")
        d.require(len(e) == 5 and
                  abs((1.+e[0]/100.)*(1.+e[1]/100.)*(1.+e[2]/100.)-1.-e[3]/100.) < .00001,
                  "volume inconsistent with sides")
        counts["outputs"] += 1
        has = [overlap(e[:i], t) for i in (3, 4, 5)]
        counts["axes"] += has[0]
        counts["shape"] += has[1]
        counts["all5"] += has[2]
        counts["pass_all"] += int(evaluation["pass_all"])
        d.require(has == sorted(has, reverse=True) and
                  (has[2] or not evaluation["pass_all"]), "non-monotonic feasibility")
    return counts


def check(prediction_name, score_name):
    pred = d.read(prediction_name)
    score = d.read(score_name)
    d.require(score["type"] == "metric_scores" and pred["type"] == "metric_prediction",
              "unknown receipt")
    d.require(all(row["development_only"] and not row["blind"] and not row["board"]
                  and not row["accuracy_verified"] for row in (pred, score)), "not development")
    d.require(score["source"] == sha256(d.path(prediction_name).read_bytes()).hexdigest() and
              score["analytic"] == pred["analytic"], "unrelated receipts")
    if score["analytic"]:
        rows = [r for r in score["rows"].values() if r["form"] != "empty"]
        d.require(len(rows) == 40, "wrong synthetic sample")
    else:
        rows = [r for r in score["rows"] if r["role"] == "measured"]
        d.require(len(rows) == 10, "wrong development sample")
    data = {m: diagnose(rows, m) for m in pred["methods"]}
    for method, record in data.items():
        print(method, record)
    return d.save("metric_budget", dict(type="metric_budget", development_only=True, board=False,
                  blind=False, analytic=score["analytic"], accuracy_verified=False, counts=data,
                  source=sha256(Path(__file__).read_bytes()).hexdigest(),
                  grade=sha256(d.path(score_name).read_bytes()).hexdigest(),
                  prediction=score["source"]))


if __name__ == "__main__":
    parser = ArgumentParser()
    parser.add_argument("prediction_name")
    parser.add_argument("score_name")
    check(**vars(parser.parse_args()))
