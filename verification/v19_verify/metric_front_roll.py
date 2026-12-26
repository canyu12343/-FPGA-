"""Single-pose feasibility on the approved 27 development bursts.

Never associate real objects across bursts. The post-seal pass can use
the split roles of a previous verified development score, never its sizes.
"""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
from pathlib import Path

import metric_runtime
if __name__ == "__main__":
    metric_runtime.single_worker()

import dev_roll as d
import metric_turn_roll as trial
import metric_regions


def record():
    import precision_benchmark as base
    d.require(trial.native.connect(), "build the static geometry kernel first")
    def source():
        current = base.source()
        for file in (__file__, trial.__file__, trial.metric_pivot.__file__, metric_runtime.__file__,
                     metric_regions.__file__):
            p = Path(file).resolve()
            current[p.relative_to(d.ROOT).as_posix()] = sha256(p.read_bytes()).hexdigest()
        return current
    frozen = source()
    rows = {}
    for token, frames, cam in base.samples():
        d.require(d.digest(frames) == token and token not in rows, "unexpected input")
        notes = {}
        accepted = trial.front_observations(frames, cam, trial.exposure(), notes)
        # Discard the four points, distance, orientation and unpaired spans.
        region = metric_regions.compare(frames, cam, trial.exposure())
        rows[token] = dict(accepted=sorted(accepted), notes=notes, region=region)
        d.require(d.digest(frames) == token, "mutated input")
        if len(rows)%9 == 0:
            print("groups", len(rows), "peak MiB", metric_runtime.peak_mib(), flush=True)
    d.require(len(rows) == 27 and frozen == source(), "unsealed trial")
    d.save("metric_front_prediction", dict(type="metric_front_prediction", rows=rows,
           development_only=True, source=frozen, board=False, blind=False, paired=False,
           peak_mib=metric_runtime.peak_mib(), accuracy_verified=False))


def check(prediction, comparison):
    roll = d.read(prediction)
    grade = d.read(comparison)
    d.require(roll["type"] == "metric_front_prediction" and not roll["paired"] and
              grade["type"] == "metric_scores" and not grade["analytic"] and
              all(r["development_only"] and not (r["board"] or r["blind"] or
                  r["accuracy_verified"]) for r in (roll, grade)), "invalid comparison")
    split = {row["source"]: row["role"] for row in grade["rows"]}
    d.require(Counter(split.values()) == dict(earlier=11, measured=10, empty=6) and
              split.keys() == roll["rows"].keys(), "unrelated archives")
    report = {}
    for group in ("measured", "earlier", "empty"):
        records = [r for key, r in roll["rows"].items() if split[key] == group]
        counts = {mode: sum(mode in r["accepted"] for r in records)
                  for mode in ("turn_pair", "pivot", "peak")}
        reasons = Counter(r["notes"].get("region", r["notes"].get("pivot", "ok"))
                          for r in records)
        report[group] = dict(n=len(records), accepted=counts, pivot=dict(reasons))
        for m in ("pivot", "yaw", "panel"):
            decisions = Counter(r["region"][m]["reason"] for r in records)
            rejects = Counter()
            for record in records:
                rejects.update(record["region"][m]["veto"])
            report[group][m+"_regions"] = dict(first_face=dict(decisions),
                                              component_veto=dict(rejects))
        print(group, report[group])
    d.save("metric_front_counts", dict(type="metric_front_counts", report=report, paired=False,
           prediction=sha256(d.path(prediction).read_bytes()).hexdigest(),
           reference=sha256(d.path(comparison).read_bytes()).hexdigest(),
           code=sha256(Path(__file__).read_bytes()).hexdigest(), development_only=True,
           accuracy_verified=False, board=False, blind=False))
    empty = report["empty"]
    d.require(not any(empty["accepted"].values()) and
              all(empty[m+"_regions"]["first_face"].get("one_verified_front", 0) == 0
                  for m in ("pivot", "yaw", "panel")), "false face on an empty control")


if __name__ == "__main__":
    parser = ArgumentParser()
    parser.add_argument("--grade", nargs=2, metavar=("PREDICTION", "SEALED_SPLIT"))
    args = parser.parse_args()
    if args.grade:
        check(*args.grade)
    else:
        record()
