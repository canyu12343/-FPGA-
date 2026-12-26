"""Produce one sealed estimate per input and method, including explicit misses."""
from collections import Counter
from pathlib import Path
from time import perf_counter

from dev_roll import require, samples, save, version, summary
from geometry_v11 import measure
from geometry_v11.optics import native
from geometry_v11.quality import visibility, solid_evidence
from geometry_v11.v19 import acquire, orthogonal

METHODS = ("auto", "six", "rotating")


def run(frames, cam):
    trace = {}
    t = perf_counter()
    try:
        state = acquire.cold(frames, cam, trace=trace)
    except measure.NUMERIC as error:
        trace["ms"] = (perf_counter()-t)*1000.
        return dict({m: dict(reason=str(error)[:72]) for m in METHODS}, trace=trace)
    try:
        six = state.review(frames)
    except measure.NUMERIC as error:
        six = dict(reason=str(error)[:72])
    trace["review_ms"] = 1000.*(perf_counter()-t)
    try:
        ev = state.evidence
        other = orthogonal.Observations(state.chart, ev.eyes, ev.observed, state.proposal).fit()
        visibility.check(frames, cam, other)
        solid_evidence.outside(other, cam, ev.observed)
    except measure.NUMERIC as error:
        other = dict(six, unchanged=str(error)[:72])
    return dict(auto=state.proposal, six=six, rotating=other, trace=trace)


def main():
    require(native.connect(), "build rays with the verified local toolchain first")
    identity = version(Path(__file__))
    results = {}
    for digest, raw, camera in samples():
        results[digest] = run(raw, camera)
    require(identity == version(Path(__file__)), "mixed source versions")
    print("cold ms p50 p90 p95 max", summary([r["trace"]["ms"] for r in results.values()]))
    print("decisions", Counter(r["auto"].get("reason", "ok") for r in results.values()))
    save("fit", dict(type="dev_prediction", source=identity, rows=results, methods=METHODS,
                     development_only=True, blind=False, board=False, accuracy_verified=False))


if __name__ == "__main__":
    main()
