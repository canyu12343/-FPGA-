"""Freeze and infer the paired-angular solver. No truth or grading code.

A fresh freeze is required before replay. Only the public analytic renderer
or the approved 27 developer bursts can enter this driver. No picture export.
"""
import argparse
from collections import Counter
from hashlib import sha256
from pathlib import Path
import re
import time

import dev_roll as d
import precision_benchmark as base
import precision_scenes as synthetic
import shape_model as angular
from geometry_v10 import signal_panel
from geometry_v11 import measure
from geometry_v11.v19 import acquire, discover_compact

METHODS = ("refine", "diagnostic", "admitted")
SOURCES = ("smoke", "analytic", "development")
TOTAL = dict(smoke=3, analytic=36, development=27)


def sha(name):
    return sha256(d.path(name).read_bytes()).hexdigest()


def source():
    record = base.source()
    for path in (__file__, synthetic.__file__, angular.__file__, signal_panel.__file__,
                 discover_compact.__file__):
        file = Path(path).resolve()
        record[file.relative_to(d.ROOT).as_posix()] = sha256(file.read_bytes()).hexdigest()
    return record


def manifest(mode):
    d.require(mode in SOURCES, "unapproved replay")
    return dict(type="shape_plan", scope=mode, source=source(),
                methods=list(METHODS), n=TOTAL[mode], hardware=False, blind=False,
                reference=False, accuracy_verified=False, diagnostic_not_publishable=True)


def checked(freeze):
    d.require(re.fullmatch(r"shape_plan_\d{8}_\d{6}_\d{6}\.json", freeze), "unexpected plan")
    data = d.read(freeze)
    d.require(data == manifest(data["scope"]), "changed sources or protocol")
    return data


def scenes(mode):
    d.require(mode in ("smoke", "analytic"), "not a renderer")
    for j, spec in enumerate(synthetic.matrix()):
        if mode == "analytic" or j in (0, 8, 10):
            yield spec


def exposures(mode):
    if mode == "development":
        # SerialReads inside this E97 reader only changes scheduling. It
        # delegates to dev_roll.samples() and never enumerates other inputs.
        yield from base.samples()
        return
    for scene in scenes(mode):
        frames = tuple(synthetic.frames(scene))
        yield d.digest(frames), frames, dict(synthetic.CAM)


def predict(frames, cam):
    d.require(set(cam) == set(measure.PARAMS), "camera interface")
    begin = time.perf_counter()
    trace = {}
    try:
        state = acquire.cold(frames, dict(cam), trace=trace, uprights=False)
    except measure.NUMERIC as exc:
        return dict({name:dict(reason=str(exc)[:72]) for name in METHODS},
                    cold_ms=1000.*(time.perf_counter()-begin), audit=dict(stage="cold"))
    ms = 1000.*(time.perf_counter()-begin)
    # Deliberately independent. Only the same measured *initial* state is
    # shared; even the baseline's fine estimate has not been computed yet.
    start = time.perf_counter()
    audit = dict(stage="geometry")
    try:
        admitted = angular.solve(state, frames, audit)
        audit["stage"] = "admitted"
    except measure.NUMERIC as exc:
        admitted = dict(reason=str(exc)[:72])
    diagnostic = audit.pop("unreleased", admitted)
    extra = 1000.*(time.perf_counter()-start)
    control = base._review(state, frames, "refine")
    return dict(refine=control, diagnostic=diagnostic, admitted=admitted, cold_ms=ms, extra_ms=extra,
                audit=audit)


def validate(box, cam):
    if "dims" not in box:
        d.require(bool(box.get("reason")), "missing decision")
        return
    shape = measure.geometry(box["dims"], box["corners"], cam, box["xyz"])
    d.require(box["accuracy_verified"] is False and "reason" not in box and
              all(d.np.allclose(shape[k], box[k], rtol=1.e-9, atol=1.e-8) for k in shape),
              "inconsistent optical and metric estimates")


def replay(freeze):
    plan = checked(freeze)
    d.require(base.native.connect(), "verified geometry kernels required")
    rows = {}
    for key, frames, cam in exposures(plan["scope"]):
        d.require(key not in rows and d.digest(frames) == key, "duplicate or changed input")
        row = predict(frames, dict(cam))
        d.require(d.digest(frames) == key, "input modified")
        for name in METHODS:
            validate(row[name], cam)
        rows[key] = row
        if len(rows) % 9 == 0:
            print("groups", len(rows), flush=True)
    d.require(len(rows) == plan["n"] and checked(freeze) == plan, "mixed sources or coverage")
    for method in METHODS:
        print(method, dict(Counter(row[method].get("reason", "model") for row in rows.values())))
    print("increment ms p50/90/95/max", d.summary([r["extra_ms"] for r in rows.values() if "extra_ms" in r]))
    return d.save("shape_predictions", dict(type="shape_predictions", plan=freeze,
                  plan_sha=sha(freeze), scope=plan["scope"], methods=plan["methods"], rows=rows,
                  hardware=False, blind=False, accuracy_verified=False, images=False))


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    group = cli.add_mutually_exclusive_group(required=True)
    group.add_argument("--freeze", choices=SOURCES)
    group.add_argument("--run")
    args = cli.parse_args()
    if args.freeze:
        d.save("shape_plan", manifest(args.freeze))
    else:
        replay(args.run)
