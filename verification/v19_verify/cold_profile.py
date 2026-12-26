"""Inclusive timings in one offline process. Never instrument the live loop."""
from collections import Counter
from contextlib import ExitStack
from functools import wraps
from time import perf_counter_ns
from unittest.mock import patch

if __name__ == "__main__":
    import metric_runtime
    metric_runtime.single_worker()

import dev_roll as d
from geometry_v11 import field_edges, field_face, field_lid, field_solve, measure
from geometry_v11.field_lab import top, rim
from geometry_v11.joint import facets, lines, bundle, uprights
from geometry_v11.optics import native, anchor, bootstrap, support, rim as fit
from geometry_v11.v19 import acquire, track_seed, refine, discover_compact, cold_seed


def main():
    d.require(native.connect(), "rays not built")
    calls = Counter()
    elapsed = Counter()
    totals = []
    active = {}

    def timed(owner, name):
        target = getattr(owner, name)
        key = owner.__name__.rsplit(".", 1)[-1]+"."+name

        @wraps(target)
        def visit(*args, **kwargs):
            if key == "anchor.adjust":
                active["short"] = False
                active["in_adjust"] = True
            start = perf_counter_ns()
            try:
                result = target(*args, **kwargs)
                if key == "bundle.quantized_observations" and active.get("in_adjust"):
                    active["short"] = min(result.counts[1:]) < 3
                return result
            finally:
                cost = perf_counter_ns()-start
                calls[key] += 1
                elapsed[key] += cost
                if key == "anchor.adjust":
                    active["in_adjust"] = False
                    if active["short"]:
                        calls["short.adjust"] += 1
                        elapsed["short.adjust"] += cost
        return patch.object(owner, name, visit)

    with ExitStack() as stack:
        stack.enter_context(patch.object(cold_seed, "prepare", lambda chart, eyes: chart))
        for owner, names in (
                (bootstrap, "lid planes modes evaluate"), (track_seed, "pairs adjudicate"),
                (anchor, "adjust"), (anchor.Linearization, "value"),
                (support, "fit dense seed"), (native.Chart, "sample chart"),
                (native.Evidence, "__init__"), (field_edges, "vertical offsets"),
                (field_lid, "observations support overrun"), (field_face, "horizontals"),
                (field_solve, "witness"), (top, "front extent terminated roof_patch"),
                (rim, "rear_candidates trace"), (fit, "fit"), (fit.Residual, "value"),
                (facets, "hypotheses outlines boundary flat_challenge"),
                (bundle, "quantized_observations"), (lines, "extract"),
                (uprights, "accumulate transitions triples"), (uprights.Columns, "modes"),
                (refine, "propose"), (discover_compact, "temporal_conflict")):
            for name in names.split():
                stack.enter_context(timed(owner, name))
        for _, frames, cam in d.samples():
            start = perf_counter_ns()
            try:
                state = acquire.cold(frames, cam, uprights=True, temporal_guard=True)
                acquire.Confirm(acquire.reviewed(state, frames, "refine"), frames[-1], None)
            except measure.NUMERIC:
                pass
            totals.append((perf_counter_ns()-start)/1e6)
    print("cold + refine + confirm ms", d.summary(totals), "total", round(sum(totals), 1))
    print("Inclusive time ms, calls, mean ms")
    for key, cost in elapsed.most_common():
        print(key, round(cost/1e6, 2), calls[key], round(cost/calls[key]/1e6, 3))
    print("peak MiB", metric_runtime.peak_mib())


if __name__ == "__main__":
    main()
