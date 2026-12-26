"""In-memory A/B of unchanged first nominations on the 27 authorized bursts.

The private hooks below are only for this single-processor experiment. No
sensor, scoring, training data, selector argument or image serialization.
"""
from collections import Counter, defaultdict
from contextlib import ExitStack
import ctypes as ct
from dataclasses import fields, is_dataclass
from datetime import datetime
from functools import wraps
from hashlib import sha256
import json
import os
from pathlib import Path
import sys
from time import perf_counter_ns, thread_time_ns
from unittest.mock import patch

if __name__ == "__main__":
    import metric_runtime
    metric_runtime.single_worker()

import dev_roll as d
from dev_roll import np, require
import scipy
from geometry_v11 import field_edges, field_face, field_lid, field_solve, measure
from geometry_v11.field_lab import solve, rim, top
from geometry_v11.joint import facets, uprights
from geometry_v11.optics import native, bootstrap
from geometry_v11.v19 import acquire, cold_kernel, cold_seed, cold_lid, cold_sides, track_seed
# Exclude one-time import costs from the first arm of the first pair.
from geometry_v11.v19 import discover_compact, refine


def active():
    if os.name != "nt":
        return thread_time_ns()
    value = ct.c_uint64()
    if not ct.windll.kernel32.QueryThreadCycleTime(ct.c_void_p(-2), ct.byref(value)):
        raise RuntimeError("thread cycle counter unavailable")
    return value.value


def compare(a, b, name):
    if type(a) is not type(b):
        raise AssertionError("type mismatch at "+name)
    if is_dataclass(a):
        for field in fields(a):
            compare(getattr(a, field.name), getattr(b, field.name), name+"."+field.name)
    elif isinstance(a, dict):
        require(a.keys() == b.keys(), "keys at "+name)
        for key in a:
            if key != "ms" and not key.endswith("_ms"):
                compare(a[key], b[key], name+"."+key)
    elif isinstance(a, (list, tuple)):
        require(len(a) == len(b), "length at "+name)
        for left, right in zip(a, b):
            compare(left, right, name)
    elif isinstance(a, (float, np.generic, np.ndarray)):
        x, y = np.asarray(a), np.asarray(b)
        require(x.shape == y.shape and x.dtype == y.dtype and x.tobytes() == y.tobytes(),
                "numeric mismatch at "+name)
    else:
        require(a == b, "value mismatch at "+name)


def inspect_call(ref, key, answers):
    @wraps(ref)
    def invoke(*args, **kwargs):
        try:
            out = ref(*args, **kwargs)
        except measure.NUMERIC as exc:
            answers[key].append(("rejected", str(exc)))
            raise
        answers[key].append(out)
        return out
    return invoke


def bind(stack, fast, answers, counters):
    """Limit each experimental substitute to one nomination in this process."""
    def unexpected(*args, **kwargs):
        raise AssertionError("crossed reference and accelerated probes")

    for original, candidate, key in (
            (field_edges, cold_lid, "vertical"), (field_edges, cold_lid, "offsets"),
            (field_face, cold_lid, "horizontals"), (field_lid, cold_lid, "observations"),
            (top, cold_lid, "front"), (top, cold_lid, "terminated"), (rim, cold_lid, "trace"),
            (facets, cold_sides, "boundary"), (facets, cold_sides, "hypotheses"),
            (uprights, cold_sides, "transitions"), (uprights, cold_sides, "accumulate")):
        owner, unused = (candidate, original) if fast else (original, candidate)
        # Retain a separate key for rim tracing and acquire's trace dictionary.
        label = "rim_trace" if key == "trace" else key
        stack.enter_context(patch.object(owner, key, inspect_call(getattr(owner, key), label, answers)))
        stack.enter_context(patch.object(unused, key, unexpected))
    for owner, key in ((bootstrap, "evaluate"), (track_seed, "adjudicate"),
                       (field_solve, "witness"), (solve, "shot")):
        target = getattr(owner, key)
        stack.enter_context(patch.object(owner, key, inspect_call(target, key, answers)))

    prepare = cold_seed.prepare

    def choose(chart, eyes):
        counters["nominations"] += 1
        selected = prepare(chart, eyes)
        if isinstance(selected, cold_seed.Nomination) != bool(fast):
            raise AssertionError("unexpected backend")
        return selected

    def traced(name):
        fn = getattr(cold_seed.Nomination, name)

        @wraps(fn)
        def call(*args):
            counters[name] += 1
            result = fn(*args)
            if result is None:
                counters["fallback"] += 1
            return result
        return staticmethod(call) if name in ("cold_stack", "cold_strips") else call

    if fast:
        for name in METHODS:
            stack.enter_context(patch.object(cold_seed.Nomination, name, traced(name)))
    else:
        # Exercise the real no-DLL path, including the normal provider selection.
        stack.enter_context(patch.object(cold_kernel, "library", lambda: None))
    stack.enter_context(patch.object(cold_seed, "prepare", choose))


METHODS = ("cold_columns", "cold_delta", "cold_offsets", "cold_stack", "cold_strips", "cold_rims")


def trial(frames, cam, fast, counters):
    trace = {}
    answers = defaultdict(list)
    answers["trace"] = trace
    costs = {}
    with ExitStack() as stack:
        bind(stack, fast, answers, counters)
        start = perf_counter_ns()
        cost = active()
        try:
            state = acquire.cold(frames, cam, trace=trace, uprights=True, temporal_guard=True)
            if isinstance(state.chart, cold_seed.Nomination):
                raise AssertionError("temporary chart escaped nomination")
            answers["seed"] = state.proposal
            reviewed = acquire.reviewed(state, frames, "refine")
            answers["reviewed"] = reviewed.proposal
            confirm = acquire.Confirm(reviewed, frames[-1], None)
            answers["provenance"] = confirm.provenance
            answers["decision"] = "ok"
        except measure.NUMERIC as exc:
            answers["decision"] = str(exc)
        costs["cycles"] = active()-cost
        costs["total_ms"] = (perf_counter_ns()-start)*1e-6
    for name in ("lid_ms", "sides_ms", "setup_ms", "confirm_ms", "review_ms"):
        costs[name] = trace.get(name, 0.)
    costs["search_ms"] = costs["lid_ms"]+costs["sides_ms"]
    return dict(answers), costs


def source():
    files = [Path(__file__), Path(d.__file__), Path(metric_runtime.__file__),
             Path(__file__).with_name("cold_build.py"), Path(__file__).with_name("cold_checks.py"),
             native.SOURCE, native.SO,
             cold_kernel.SOURCE, cold_kernel.paths()[0]]
    for module in ("field_corner", "field_edges", "field_face", "field_lid",
                   "field_lab/top", "field_lab/rim", "field_lab/silhouette", "field_lab/solve",
                   "joint/facets", "joint/uprights", "joint/current", "joint/inference",
                   "optics/native", "optics/bootstrap", "optics/rim", "optics/anchor",
                   "optics/support", "v19/acquire", "v19/track_seed", "v19/refine",
                   "v19/cold_kernel", "v19/cold_seed", "v19/cold_lid", "v19/cold_sides",
                   "v19/discover_compact"):
        files.append(d.CORE/(module+".py"))
    return {p.relative_to(d.ROOT).as_posix(): cold_kernel.digest(p) for p in files}


def save(report):
    folder = cold_kernel.OUTPUT
    require(folder.parent == d.OUT and folder.resolve() == folder, "redirected receipt folder")
    target = folder/("compare_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
    tag = target.with_suffix(".sha256")
    require(target.resolve() == target and tag.resolve() == tag, "redirected receipt")
    payload = json.dumps(report, sort_keys=True, allow_nan=False,
                         separators=(",", ":")).encode("ascii")
    with target.open("xb") as f:
        f.write(payload)
    with tag.open("x", encoding="ascii") as f:
        f.write(sha256(payload).hexdigest()+"\n")
    print("Saved aggregate only", target.name, sha256(payload).hexdigest())


def main():
    require(native.connect() and cold_kernel.library() is not None, "build kernels first")
    version = source()
    timings = defaultdict(list)
    counts = Counter()
    reasons = Counter()
    counters = [Counter(), Counter()]
    for i, (_, frames, cam) in enumerate(d.samples()):
        pair = {}
        for fast in (i % 2, 1-i % 2):
            pair[fast] = trial(frames, cam, fast, counters[fast])
        a, b = pair[0][0], pair[1][0]
        compare(a, b, "nomination")
        reasons[a["decision"]] += 1
        for key, results in a.items():
            if isinstance(results, list):
                counts[key] += len(results)
        for name in pair[0][1]:
            values = [pair[k][1][name] for k in (0, 1)]
            timings[name].append(values)
            if a["decision"] == "ok" and name == "total_ms":
                timings["accepted_ms"].append(values)
    print("Identical", dict(counts), "decisions", dict(reasons))
    require(sum(reasons.values()) == 27 and reasons["ok"] == 19, "unexpected coverage")
    require(counters[0] == Counter(nominations=27) and counters[1]["nominations"] == 27
            and all(counters[1][name] > 0 for name in METHODS) and not counters[1]["fallback"],
            "incomplete native exercise")
    print("Accelerated calls", dict(counters[1]))
    summary = {}
    for key, values in timings.items():
        a, b = np.asarray(values).T
        reduction = round(100.*(1.-b.sum()/a.sum()), 2)
        summary[key] = dict(count=len(a), reference=d.summary(a), candidate=d.summary(b),
                            reduction_pct=reduction, improved=int((b < a).sum()))
        print(key, summary[key])
    peak = metric_runtime.peak_mib()
    print("peak MiB", peak)
    require(source() == version, "source changed during comparison")
    save(dict(type="v19_first_model_equivalence", source=version,
              development_only=True, board=False, blind=False, accuracy_verified=False,
              runtime=dict(python=sys.version.split()[0], numpy=np.__version__,
                           scipy=scipy.__version__, opencv=d.cv2.__version__),
              independent_exposures_after_anchor=0, single_cpu=True, timing=summary,
              percentiles=[50, 90, 95, 100], matched=counts, decisions=reasons,
              native_calls=counters[1], peak_mib=peak))


if __name__ == "__main__":
    main()
