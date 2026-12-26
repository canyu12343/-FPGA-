"""Grade only a complete simulated two-pose run. No real identities are used."""
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path

import metric_runtime
if __name__ == "__main__":
    metric_runtime.single_worker()

import metric_turn_roll as harness
import dev_roll as d


def grade(name):
    seal = d.read(name)
    d.require(seal["type"] == "metric_turn_prediction" and seal["analytic"] and
              seal["development_only"] and not (seal["board"] or seal["blind"] or
              seal["accuracy_verified"]) and tuple(seal["methods"]) == harness.METHODS,
              "wrong receipt")
    version = harness.fingerprint()
    d.require(version == seal["source"], "changed observation protocol")
    # Additional dependencies of the grader cannot appear in a prediction.
    import precision_synthetic_score as post
    results = {}
    for group in harness.cases():
        keys = [d.digest(tuple(harness.optics.frames(item))) for item in group]
        token = sha256("".join(keys).encode("ascii")).hexdigest()
        d.require(token not in results and token in seal["rows"], "changed optical scene")
        estimates = seal["rows"][token]
        scores = {}
        for method in harness.METHODS:
            observation = {"front": 0, "inclined": 2}.get(method, 1)
            scores[method] = post.score(group[observation], estimates[method])
        results[token] = dict(scores, form=group[0].form, distance=group[0].distance,
                              surface=group[0].material)
    d.require(len(results) == 24 and results.keys() == seal["rows"].keys(), "incomplete study")
    empty = [r for r in results.values() if r["form"] == "empty"]
    full = [r for r in results.values() if r["form"] != "empty"]
    d.require(len(empty) == 4 and len(full) == 20, "wrong number of controls")
    reports = {}
    for method in harness.METHODS:
        report = dict(overall=post.summary(full, method), false=sum(r[method]["false"] for r in empty))
        for factor in ("form", "distance", "surface"):
            for k in sorted({r[factor] for r in full}):
                subset = [r for r in full if r[factor] == k]
                report[f"{factor}_{k}"] = post.summary(subset, method)
        reports[method] = report
        print(method, report["overall"], "false", report["false"])
        print({k: [r["outputs"], r["sides"], r["all5"]] for k, r in report.items()
               if isinstance(r, dict)})
    now = harness.fingerprint()
    d.require(all(now[p] == val for p, val in version.items()), "geometry changed during grading")
    d.save("metric_turn_scores", dict(type="metric_turn_scores", rows=results, summary=reports,
           analytic=True, board=False, blind=False, development_only=True, accuracy_verified=False,
           source=sha256(d.path(name).read_bytes()).hexdigest(),
           grading={p.name: sha256(p.read_bytes()).hexdigest()
                    for p in (Path(__file__), Path(post.__file__))},
           peak_mib=metric_runtime.peak_mib()))
    d.require(not any(r["false"] for r in reports.values()), "false solution on empty controls")


if __name__ == "__main__":
    cli = ArgumentParser()
    cli.add_argument("name")
    grade(cli.parse_args().name)
