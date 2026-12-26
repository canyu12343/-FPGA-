"""Independent geometric scoring. Only run after metric_roll seals a full set."""
from argparse import ArgumentParser
from hashlib import sha256
import math
from pathlib import Path
import metric_runtime

if __name__ == "__main__":
    metric_runtime.single_worker()

import dev_roll as d
from dev_roll import np
import grade
import metric_roll as roll
import precision_synthetic_score as generated


def postcheck(measured, scores):
    """Do not substitute an inferred range for the operator's ground tape."""
    from joint_score import history, sealed
    import studio_archive
    items, _, gauges, _, _, _ = sealed(history.JOINT_PRED, archived_e97=True)
    cam = studio_archive.station()[1]
    baseline = cam["baseline_mm"]
    records = {r["source"]: r for r in scores if r["role"] == "measured"}
    checks = {}
    for key, row in gauges.items():
        if row["split"] != "dev_tune":
            continue
        token = items[key]["sensor_sha256"]
        entry = measured[token]
        length = float(row["ground_center_mm"])
        elevation = float(row["camera_height_mm"])
        height = float(row["H_mm"])
        hyp = math.hypot(length, elevation-.5*height)
        label = float(row["dist_true_mm"])
        d.require(abs(hyp-label) <= .00051 and token in records, "inconsistent recorded range")
        check = dict(ground_mm=length, elevation_mm=elevation, height_mm=height,
                     range_mm=label, difference_mm=hyp-label)
        checks[token] = check
        if "corners" not in entry["refine"]:
            continue
        support = entry["trace"]["floor"]
        n = np.asarray(support["normal"])
        optical = np.array([.5*baseline, 0., 0.])
        center = np.mean(entry["refine"]["corners"], 0)-optical
        check.update(estimate_ground_mm=float(np.linalg.norm(center-n*(center@n))),
                     estimate_elevation_mm=float(support["height_mm"]+optical@n))
    d.require(len(checks) == len(records) == 10, "incomplete gauge comparison")
    return checks


def analytic(data, methods):
    rows = {}
    for scene in roll.matrix():
        token = d.digest(tuple(roll.optical.frames(scene)))
        d.require(token in data and token not in rows, "mismatched analytic inputs")
        record = {method: generated.score(scene, data[token][method]) for method in methods}
        rows[token] = dict(record, form=scene.form, distance=scene.distance,
                           yaw=scene.angle, surface=scene.material)
    d.require(rows.keys() == data.keys() and len(rows) == 44, "incomplete stress set")
    targets = [r for r in rows.values() if r["form"] != "empty"]
    empty = [r for r in rows.values() if r["form"] == "empty"]
    results = {}
    for method in methods:
        false = sum(r[method]["false"] for r in empty)
        report = dict(all=generated.summary(targets, method), empty=len(empty), false=false)
        for field in ("form", "distance", "yaw", "surface"):
            for k in sorted({r[field] for r in targets}):
                group = [r for r in targets if r[field] == k]
                report[f"{field}_{k}"] = generated.summary(group, method)
        results[method] = report
        print(method, "false", false, "of", len(empty), report["all"])
        print({k: [x["outputs"], x["sides"], x["all5"]] for k, x in report.items()
               if isinstance(x, dict)})
    return rows, results


def main(name):
    seal = d.read(name)
    d.require(seal["type"] == "metric_prediction" and seal["source"] == roll.stamp() and
              tuple(seal["methods"]) in (roll.METHODS, roll.COVERAGE) and seal["development_only"] and
              not (seal["accuracy_verified"] or seal["blind"] or seal["board"]),
              "unverified or changed inputs")
    candidates = seal["rows"]
    methods = tuple(seal["methods"])
    if seal["analytic"]:
        scores, summary = analytic(candidates, methods)
        gauge = {}
    else:
        scores = grade.evaluate(candidates, methods)
        summary = grade.report(scores, methods)
        gauge = postcheck(candidates, scores)
    d.require(seal["source"] == roll.stamp(), "geometry code changed during audit")
    modules = [Path(path) for path in [__file__, grade.__file__, generated.__file__]]
    d.save("metric_scores", dict(type="metric_scores", analytic=seal["analytic"],
           compact=seal["compact"], rows=scores, summary=summary, tape=gauge,
           source=sha256(d.path(name).read_bytes()).hexdigest(),
           grading={p.name: sha256(p.read_bytes()).hexdigest() for p in modules},
           peak_mib=metric_runtime.peak_mib(),
           development_only=True, board=False, blind=False, accuracy_verified=False))
    d.require(not any(x["false"] for x in summary.values()), "empty-scene false alarm")


if __name__ == "__main__":
    cli = ArgumentParser()
    cli.add_argument("name")
    main(cli.parse_args().name)
