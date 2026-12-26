"""Single-worker measurement experiment, immutable E97 or analytical sensors.

Every observation reaches the same solver. IDs and metadata are only attached
after measurement. No quantitative label enters this process for the archive.
"""
from argparse import ArgumentParser
from collections import Counter
from dataclasses import replace
from hashlib import sha256
from pathlib import Path
from time import perf_counter

import metric_runtime


if __name__ == "__main__":
    metric_runtime.single_worker()

import dev_roll as d
import precision_benchmark as base
import precision_scenes as optical
from geometry_v11 import measure
from geometry_v11.optics import projective as pg
from geometry_v11.quality import slabs
from geometry_v11.v19 import acquire, discover_compact, metric, metric_axis
import metric_interval
import metric_views
import metric_components

METHODS = ("refine", "metric", "required_height", "joint_only", "one_span", "interval", "views")
COVERAGE = ("refine", "components")


def isolated(state, previous):
    """Raw common-ground candidate for diagnosis only. Cannot reach the station."""
    pose = pg.Pose.read(previous["corners"], state.chart.cam)
    ev = state.evidence
    experiment = metric.metric_fit.analyse(ev, state.chart, pose)
    system = slabs.preparation(state.chart, ev.eyes, *ev.observed, state.proposal, photometry=False)
    candidate, _ = experiment.fit(system=system)
    box = measure.geometry(candidate.side[[1, 2, 0]], candidate.points(), pose.cam)
    return dict(box, tested_only=True, released=False)


class Scene(optical.Scene):
    """New analytic objects and noise, separate from the V19 precision roll."""
    @property
    def dims(self):
        if self.form == "tall":
            return 416., 178., 368.
        return (274., 127., 161.) if self.form == "broad" else (212., 49., 109.)


def matrix():
    # Rotate in both directions. A high carton hides its roof even though
    # the floor and both front faces can still be present in the input.
    count = 0
    for i, distance in enumerate((500, 1000, 2000, 3000)):
        for material in ("print", "weak"):
            for shape in ("broad", "slender", "tall"):
                if shape == "tall" and distance < 2000:
                    continue
                for angle in (0, -37 if i % 2 else 27):
                    count += 1
                    yield Scene(distance, material, angle, shape, 83100+count)
        yield Scene(distance, "floor", 0, "empty", 83200+i)


def observations(analytic):
    if analytic:
        for scene in matrix():
            frames = tuple(optical.frames(scene))
            yield d.digest(frames), frames, dict(optical.CAM)
    else:
        yield from base.samples()


def stamp():
    check = base.source()
    for f in (__file__, optical.__file__, discover_compact.__file__, metric_runtime.__file__,
              metric_interval.__file__, metric_views.__file__, metric_components.__file__):
        p = Path(f).resolve()
        check[p.relative_to(d.ROOT).as_posix()] = sha256(p.read_bytes()).hexdigest()
    return check


def predict(frames, camera, *, compact, coverage=False):
    trace = {}
    start = perf_counter()
    try:
        state = acquire.cold(frames, camera, trace=trace, compact=compact, temporal_guard=True)
        installed = acquire.reviewed(replace(state, trace=dict(trace)), frames, "refine")
    except measure.NUMERIC as exc:
        row = dict({method: dict(reason=str(exc)[:72]) for method in
                    (COVERAGE if coverage else METHODS)}, trace=trace,
                   first_ms=1.e3*(perf_counter()-start))
        if coverage and str(exc) == "missing_views":
            details = dict(applied=False)
            try:
                row["components"] = metric_components.attempt(frames, camera, trace, details)
            except measure.NUMERIC as err:
                details["reason"] = str(err)[:72]
            row["component_audit"] = details
        return row
    row = dict(refine=installed.proposal, trace=trace, first_ms=1.e3*(perf_counter()-start))
    if coverage:
        return dict(row, components=installed.proposal)
    start = perf_counter()
    try:
        checked = metric.install(state, installed, frames)
        info = checked.trace["metric"]
        row["metric"] = checked.proposal
        row["audit"] = info
        repeated = info.get("height", {}).get("status") == "repeatable"
        row["required_height"] = (checked.proposal if repeated else
                                  dict(reason="unsupported_metric_height"))
    except measure.NUMERIC as exc:
        row["metric"] = row["required_height"] = dict(reason=str(exc)[:72])
    row["check_ms"] = 1.e3*(perf_counter()-start)
    try:
        row["joint_only"] = isolated(state, installed.proposal)
    except measure.NUMERIC as exc:
        row["joint_only"] = dict(reason=str(exc)[:72])
    start = perf_counter()
    try:
        axis = metric_axis.install(state, installed, frames)
        row["axis_audit"] = axis.trace["metric_axis"]
        row["one_span"] = axis.proposal
    except measure.NUMERIC as exc:
        row["one_span"] = dict(reason=str(exc)[:72])
    row["axis_ms"] = 1.e3*(perf_counter()-start)
    audit = {}
    try:
        row["interval"] = metric_interval.attempt(state, installed, frames, audit)
    except measure.NUMERIC as exc:
        row["interval"] = dict(reason=str(exc)[:72])
    row["interval_audit"] = audit
    audit = {}
    start = perf_counter()
    try:
        row["views"] = metric_views.attempt(state, installed, frames, audit)
    except measure.NUMERIC as exc:
        row["views"] = dict(reason=str(exc)[:72])
    row["views_audit"] = audit
    row["views_ms"] = 1.e3*(perf_counter()-start)
    return row


def run(analytic, compact, coverage=False):
    methods = COVERAGE if coverage else METHODS
    d.require(not coverage or compact, "coverage requires base compact protocol")
    initial = stamp()
    d.require(base.native.connect(), "build the local optical kernel first")
    rows = {}
    for key, frames, camera in observations(analytic):
        d.require(key not in rows and d.digest(frames) == key, "repeated or modified observations")
        rows[key] = predict(frames, camera, compact=compact, coverage=coverage)
        d.require(d.digest(frames) == key, "changed sensor data")
        if len(rows) % 9 == 0:
            print("groups", len(rows), "peak MiB", metric_runtime.peak_mib(), flush=True)
    d.require(len(rows) == (44 if analytic else 27) and initial == stamp(), "incomplete roll")
    print("output", {m: sum("dims" in r[m] for r in rows.values()) for m in methods})
    print("reasons", Counter(r["audit"].get("reason", "fit") for r in rows.values() if "audit" in r))
    print("check ms", d.summary([r["check_ms"] for r in rows.values() if "check_ms" in r]))
    print("axis ms", d.summary([r["axis_ms"] for r in rows.values() if "axis_ms" in r]))
    print("views ms", d.summary([r["views_ms"] for r in rows.values() if "views_ms" in r]))
    for branch in ("axis_audit", "interval_audit", "views_audit", "component_audit"):
        print(branch, Counter(r[branch].get("reason", "fit") for r in rows.values() if branch in r))
    d.save("metric_prediction", dict(type="metric_prediction", rows=rows,
           methods=methods, source=initial, analytic=analytic, compact=compact,
           peak_mib=metric_runtime.peak_mib(), development_only=True,
           accuracy_verified=False, blind=False, board=False))


if __name__ == "__main__":
    cli = ArgumentParser()
    cli.add_argument("--analytic", action="store_true")
    cli.add_argument("--compact", action="store_true")
    cli.add_argument("--coverage", action="store_true")
    run(**vars(cli.parse_args()))
