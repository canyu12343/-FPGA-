"""Post-seal bound for a common scale change. Never imported by model fitting.

An omniscient scalar k is allowed *separately for each measurement*, with
all lengths and R multiplied by k and volume by k^3. The result is an
upper bound on this family, never a new predictor or a correction table.
"""
import argparse
from hashlib import sha256
import math
from pathlib import Path
import re

import dev_roll as d


def interval(ratios, e, indices):
    """Open interval for a positive multiplier. Empty if lo >= hi."""
    d.require(0. <= e <= 1., "error bound")
    lo, hi = 0., math.inf
    for j in indices:
        r = ratios[j]
        d.require(math.isfinite(r) and r > 0., "invalid ratio")
        exp = 1./3. if j == 3 else 1.
        lo = max(lo, ((1.-e)/r)**exp)
        hi = min(hi, ((1.+e)/r)**exp)
    return lo, hi


def feasible(ratios, e, indices):
    lo, hi = interval(ratios, e, indices)
    return lo < hi and not math.isclose(lo, hi, rel_tol=1.e-13)


def minimum(ratios, indices=range(5)):
    """Infimum of the worst absolute relative error, in percent."""
    low, high = 0., 1.
    for _ in range(49):
        e = (low+high)/2.
        lo, hi = interval(ratios, e, indices)
        if lo < hi:
            high = e
        else:
            low = e
    return 100.*high


def analyse(estimate, truth, limit):
    d.require(len(estimate) == len(truth) == 5 and 0 < limit < 100, "five quantities")
    for v in (estimate, truth):
        d.require(all(math.isfinite(x) and x > 0. for x in v) and
                  math.isclose(v[3], math.prod(v[:3])*.001, rel_tol=1.e-8), "inconsistent volume")
    r = [x/y for x, y in zip(estimate, truth, strict=True)]
    e = limit/100.
    # The same elimination of k can be checked directly without a solver.
    ratio = r[3]/r[4]**3
    lo, hi = (1.-e)/(1.+e)**3, (1.+e)/(1.-e)**3
    vr = feasible(r, e, (3, 4))
    if not (math.isclose(ratio, lo, rel_tol=1.e-11) or math.isclose(ratio, hi, rel_tol=1.e-11)):
        d.require(vr == (lo < ratio < hi), "volume-distance invariant")
    logs = [math.log(v) for v in r[:3]]
    mass = sum(abs(t) for t in logs)
    return dict(angular_vol_error_pct=100.*(ratio-1.),
                required_open_pct=[100.*(lo-1.), 100.*(hi-1.)],
                side_possible=feasible(r, e, range(3)), vol_range_possible=vr,
                all_possible=feasible(r, e, range(5)), minimum_worst_pct=minimum(r),
                actual_sides=max(abs(v-1.) for v in r[:3]) < e,
                actual_all=max(abs(v-1.) for v in r) < e,
                cancelled_log_fraction=max(0., 1.-abs(sum(logs))/mass) if mass else 0.)


def previous(predict, score):
    """Strict binding to the unchanged E97 developer audit, without any pixels."""
    for name, stem in ((predict, "precision_predictions"), (score, "precision_scores")):
        d.require(re.fullmatch(stem+r"_\d{8}_\d{6}_\d{6}\.json", name), "unexpected receipt")
    p, s = d.read(predict), d.read(score)
    for report, typ in ((p, "precision_predictions"), (s, "precision_development_score")):
        d.require(report["type"] == typ and report["development_only"] is True and
                  all(report[k] is False for k in ("accuracy_verified", "board", "blind")), "not dev")
    d.require(s["source"] == sha256(d.path(predict).read_bytes()).hexdigest(), "wrong prediction")
    d.require(len(s["rows"]) == len(p["rows"]) == 27 and
              {r["source"] for r in s["rows"]} == set(p["rows"]), "inputs changed")
    d.require([sum(r["role"] == k for r in s["rows"]) for k in ("measured", "earlier", "empty")]
              == [10, 11, 6], "wrong population")
    for row in s["rows"]:
        data = p["rows"][row["source"]]
        for name in p["methods"]:
            accepted = "dims" in data[name]
            if row["role"] == "empty":
                d.require(row[name]["false"] == accepted, "empty decision")
                continue
            d.require(accepted == ("estimate" in row[name]), "wrong decision")
            if accepted:
                target = [*data[name]["dims"], data[name]["volume_cm3"]]
                if row["role"] == "measured":
                    target.append(data[name]["rig_range_mm"])
                d.require(d.np.allclose(row[name]["estimate"], target, rtol=1.e-9, atol=1.e-8),
                          "different prediction")
    return p, s


def main(predict, score):
    p, s = previous(predict, score)
    result = {}
    for name in p["methods"]:
        rows = []
        for row in sorted([r for r in s["rows"] if r["role"] == "measured"], key=lambda z:z["tier"]):
            record = row[name]
            if "estimate" not in record:
                rows.append(dict(tier=row["tier"], missing=True))
                continue
            one = analyse(record["estimate"], record["truth"], record["limit_pct"])
            d.require(one["actual_all"] == record["pass_all"] and
                      one["actual_sides"] == record["pass_sides"], "different scoring")
            d.require(not one["all_possible"] or one["vol_range_possible"], "intersection violated")
            rows.append(dict(tier=row["tier"], **one))
        summary = {k:sum(r.get(k, False) for r in rows) for k in
                   ("actual_sides", "side_possible", "actual_all", "vol_range_possible", "all_possible")}
        result[name] = dict(rows=rows, summary=summary)
        print(name, summary)
    values = [r for r in result["refine"]["rows"] if not r.get("missing")]
    print("refine min worst %", d.np.round([r["minimum_worst_pct"] for r in values], 3))
    print("refine angular volume error %", d.np.round([r["angular_vol_error_pct"] for r in values], 3))
    d.save("shape_bound", dict(type="offline_common_scale_ceiling", prediction=s["source"],
            score=sha256(d.path(score).read_bytes()).hexdigest(),
            grader=sha256(Path(__file__).read_bytes()).hexdigest(), data=result,
            development_only=True, blind=False, board=False, deployable=False))


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("predict")
    cli.add_argument("score")
    main(**vars(cli.parse_args()))
