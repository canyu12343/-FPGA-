"""Compare E99 local cold kernels on E97 development pixels, one group in memory.

No camera access. The E97 scenes are stationary controls, not E99 live timings.
One invocation freezes all arms. The separate grader can only read the seal.
"""
from argparse import ArgumentParser
from collections import Counter
import ctypes as ct
from hashlib import sha256
import json
import os
from pathlib import Path
import re
from statistics import median
import sys
from time import perf_counter
from types import SimpleNamespace
import unittest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
BASE = ROOT/".sim_out"/"v20"/"recovery_match"
sys.path[:0] = [str(HERE.parent), str(HERE.parent/"registration")]
from rim_accelerate import budget


def reserve():
    # Account for the single 8-frame read alongside the working planes. The
    # synthetic probe has a smaller, separate Job. No change in other processes.
    if not sys.flags.no_user_site or not sys.dont_write_bytecode:
        raise SystemExit("use python -s -B -X utf8")
    if os.name != "nt" or ct.sizeof(ct.c_void_p) != 8:
        raise SystemExit("requires_win64")
    if not hasattr(budget, "job"):
        budget.LIMIT = 298*budget.MIB
        budget.reserve()
    budget.check()
    import shutil
    if shutil.disk_usage(ROOT).free < 10*1024**3:
        raise SystemExit("low_disk")


if __name__ == "__main__":
    reserve()

import observations
from observations import d, measure, native, tr
from geometry_v11.v19 import acquire, cold_kernel
from geometry_v11.v20.reentry import cold_math, local, parallel_nomination as pn
from rim_accelerate import probe
from rim_batch.test_batch import exact
import floor_consensus

ARMS = ("refine", "two_walls", "spatial")
PIN = "3e96a18a32d0d0be49e369f4fe63d024552122fc3b5bde1e2893f2c5ec843545"


def version():
    files = [Path(observations.__file__), Path(tr.__file__)]
    for pkg in (HERE, HERE.parent/"floor_consensus", HERE.parent/"rim_accelerate",
                HERE.parent/"rim_batch", HERE.parent/"nomination_speed"):
        files.extend(p for p in pkg.iterdir() if p.suffix in (".cpp", ".py"))
    return sha256(payload(d.version(*files))).hexdigest()


def payload(obj):
    return json.dumps(obj, default=d.plain, ensure_ascii=True, sort_keys=True,
                      allow_nan=False, separators=(",", ":")).encode("ascii")


def folder(label):
    d.require(re.fullmatch("[a-z][a-z0-9_]{0,26}", label), "unsafe_label")
    path = BASE/label
    d.require(path.resolve() == path, "redirected_run")
    return path


def publish(path, obj):
    data = payload(obj)
    if not path.exists():
        temp = path.with_suffix(".writing")
        with temp.open("xb") as f:
            f.write(data)
        temp.rename(path)
    d.require(path.read_bytes() == data, "immutable_record")
    return sha256(data).hexdigest()


def timed(call):
    start = perf_counter()
    try:
        out = call()
    except measure.NUMERIC as exc:
        out = {"reason": str(exc)[:90] or "refused"}
    return out, 1000*(perf_counter()-start)


class Compare:
    """Sequential control. The old result is always sent to the join."""
    def __init__(self, accelerated, kernels, new_first):
        self.accelerated = accelerated
        self.kernels = kernels
        self.new_first = new_first
        self.timing = {}

    def search(self, chart, nominee, ev, frames, probes, options, checkpoint, trace):
        inputs = (*ev.observed, *ev.eyes)
        d.require(self.accelerated.accepts("rim", chart, inputs, self.kernels, True),
                  "kernel_fallback")
        out = {}
        for flag in (self.new_first, not self.new_first):
            events = []
            call = self.accelerated.compute if flag else pn._compute
            value, ms = timed(lambda: call("rim", chart, inputs, self.kernels, True, events.append))
            out[flag] = value, events
            self.timing["fast_ms" if flag else "original_ms"] = ms
        exact(unittest.TestCase(), out[False], out[True])
        hits = out[False][0]
        self.timing.update(checks=len(out[False][1]), candidates=len(hits) if isinstance(hits, list) else -1,
                           first="fast" if self.new_first else "original", exact=True)

        def combine(primary):
            if isinstance(hits, dict):
                raise ValueError(hits["reason"])
            return primary + hits

        lid = pn._compute("lid", chart, inputs, self.kernels, True, checkpoint)
        sides = pn.solve.shot(lambda: pn.track_seed.pairs(
            nominee, ev, frames, probes=probes, checkpoint=checkpoint, partition=combine,
            full_face=options["full_face"]))
        return lid, sides


def arm(frames, cam, compare, spatial):
    trace = {}
    delegate = SimpleNamespace(**vars(local))
    if spatial:
        delegate.ground = floor_consensus

    def run():
        initial = acquire.cold(frames, dict(cam), trace=trace, uprights=False, temporal_guard=True,
                               facet_slot=[], local=delegate, parallel=compare,
                               nomination_math=compare.kernels)
        value = acquire.reviewed(initial, frames, "refine")
        local.certify(initial, value)
        return tr.shape(value.proposal, cam)

    result, _ = timed(run)
    audit = dict(compare.timing)
    audit.update(floor=bool(trace.get("floor_observed")), setup_ms=trace.get("setup_ms"),
                 floor_ms=trace.get("floor_ms"), sides=trace.get("sides"), lid=trace.get("lid"))
    return result, audit

def predict(label):
    reserve()
    path = folder(label)
    path.mkdir(parents=True, exist_ok=True)
    d.require(not (path/"prediction.json").exists(), "already_sealed")
    source = version()
    anchor = (d.OUT/"duel_a_pred_20261227_125726_761841.json").read_bytes()
    d.require(sha256(anchor).hexdigest() == PIN, "archived_development_control")
    controls = json.loads(anchor)["rows"]
    publish(path/"start.json", dict(kind="local-rim-1", source=source, ref=PIN,
                                   arms=ARMS, numpy=d.np.__version__))
    kernels = cold_math.load()
    d.require(native.connect() and cold_kernel.library() and kernels is not None, "native_libraries")
    rows, summary = {}, {}
    with probe.trial() as fast:
        for i, (key, frames, cam) in enumerate(observations.samples()):
            budget.check()
            d.require(observations.ungraded() and len(frames) == 8 and key not in rows and
                      key in controls and key == d.digest(frames), "sensor_identity")
            dest = path/f"case{i:02d}.json"
            if not dest.exists():
                row = {"refine": controls[key]["refine"]}
                timings = {}
                # Alternate both floor and kernel order. No per-case routing.
                for spatial in (bool(i & 1), not bool(i & 1)):
                    method = ARMS[1+int(spatial)]
                    comp = Compare(fast, kernels, bool((i >> 1) & 1) != spatial)
                    row[method], timings[method] = arm(frames, cam, comp, spatial)
                d.require(key == d.digest(frames), "input_mutation")
                publish(dest, dict(source=source, key=key, row=row, timings=timings))
                print("done", i+1, flush=True)
            item = json.loads(dest.read_bytes())
            d.require(item["key"] == key and item["source"] == source and
                      set(item["row"]) == set(ARMS), "changed_record")
            rows[key], summary[key] = item["row"], item["timings"]
            del frames
    d.require(set(rows) == set(controls) and len(rows)==27 and source == version()
              and observations.ungraded(), "unsealed_run")
    for name in ARMS[1:]:
        visits = [v[name] for v in summary.values() if v[name].get("exact")]
        print(name, len(visits), "rim pairs",
              [round(median(r[k] for r in visits), 3) for k in ("original_ms", "fast_ms")] if visits else [],
              dict(Counter(v[name].get("reason", "solid") for v in rows.values())))
    peak = budget.check()
    signature = publish(path/"prediction.json", dict(source=source, ref=PIN, arms=ARMS,
        rows=rows, summary=summary, peak=peak, development_only=True, held_out=False,
        accuracy_verified=False, live=False, synthetic=False, epoch=97, numpy=d.np.__version__))
    print("READY", label, signature, peak)


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("label")
    predict(**vars(parser.parse_args()))
