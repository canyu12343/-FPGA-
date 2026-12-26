"""Seal and replay the stereo endpoint supplement. No access to measurements."""
import argparse
from collections import Counter
from hashlib import sha256
from pathlib import Path
import re
import time

import dev_roll as d
import shape_cap as cap
import shape_run as common
from geometry_v11 import measure
from geometry_v11.v19 import acquire

METHODS = ("refine", "diagnostic", "admitted")


def manifest(scope):
    d.require(scope in common.SOURCES, "unapproved replay")
    source = common.source()
    for file in (Path(__file__), Path(cap.__file__)):
        source[file.resolve().relative_to(d.ROOT).as_posix()] = sha256(file.read_bytes()).hexdigest()
    return dict(type="shape_cap_plan", scope=scope, source=source, n=common.TOTAL[scope],
                methods=list(METHODS), compact=scope != "development", no_background=True,
                prior_accepted=True, supplement_only="unresolved", diagnostic_undo_band=True,
                hardware=False, blind=False, accuracy_verified=False)


def checked(name):
    d.require(re.fullmatch(r"shape_cap_plan_\d{8}_\d{6}_\d{6}\.json", name), "unexpected plan")
    data = d.read(name)
    d.require(data == manifest(data["scope"]), "altered sources or protocol")
    return data


def predict(frames, cam, *, compact):
    """Compact nomination is an experiment-wide switch shared with the control."""
    d.require(set(cam) == set(measure.PARAMS), "calibration interface")
    t = time.perf_counter()
    trace = {}
    try:
        state = acquire.cold(frames, dict(cam), trace=trace, uprights=False, compact=compact)
    except measure.NUMERIC as exc:
        return dict({name:dict(reason=str(exc)[:72]) for name in METHODS},
                    cold_ms=1000.*(time.perf_counter()-t), audit=dict(stage="cold"))
    t0 = time.perf_counter()
    prior = common.base._review(state, frames, "refine")
    t1 = time.perf_counter()
    audit = dict(stage="endpoint", previous=trace["source"])
    try:
        witness = cap.solve(state, frames, prior, audit)
    except measure.NUMERIC as exc:
        witness = dict(reason=str(exc)[:72])
    installed = "dims" in witness and audit.get("roof") == "unresolved"
    veto = witness.get("reason") in ("poor_signal", "burst_required")
    result = witness if installed or veto else prior
    audit.update(installed=installed, veto=veto)
    return dict(refine=prior, diagnostic=witness, admitted=result, audit=audit,
                cold_ms=1000.*(t0-t), control_ms=1000.*(t1-t0), extra_ms=1000.*(time.perf_counter()-t1))


def replay(name):
    plan = checked(name)
    d.require(common.base.native.connect(), "verified geometry kernels required")
    rows = {}
    for key, frames, cam in common.exposures(plan["scope"]):
        d.require(key not in rows and d.digest(frames) == key, "duplicate or changed input")
        row = predict(frames, cam, compact=plan["compact"])
        d.require(d.digest(frames) == key, "mutated input")
        for branch in METHODS:
            common.validate(row[branch], cam)
        rows[key] = row
        if len(rows) % 9 == 0:
            print("groups", len(rows), flush=True)
    d.require(len(rows) == plan["n"] and checked(name) == plan, "mixed build or incomplete replay")
    for branch in METHODS:
        print(branch, dict(Counter(row[branch].get("reason", "model") for row in rows.values())))
    print("endpoint attempts", sum(r["audit"].get("attempted", False) for r in rows.values()))
    print("installed", sum(r["audit"].get("installed", False) for r in rows.values()))
    print("increment ms", d.summary([r["extra_ms"] for r in rows.values() if "extra_ms" in r]))
    return d.save("shape_cap_predictions", dict(type="shape_cap_predictions", plan=name,
                  plan_sha=common.sha(name), scope=plan["scope"], methods=plan["methods"],
                  rows=rows, hardware=False, blind=False, accuracy_verified=False, images=False))


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    group = cli.add_mutually_exclusive_group(required=True)
    group.add_argument("--freeze", choices=common.SOURCES)
    group.add_argument("--run")
    args = cli.parse_args()
    if args.freeze:
        d.save("shape_cap_plan", manifest(args.freeze))
    else:
        replay(args.run)
