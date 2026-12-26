"""Analytic two-position acquisition study. No archive, network or labels.

Each trial observes one object rotated about its footprint center. Paired
states are scoped to the current trial only. The single-view comparison uses
fresh independent exposures. Synthetic identities are explicit harness keys,
never board telemetry, locator receipts, trusted calibration or frame times.
"""
from argparse import ArgumentParser
from dataclasses import replace
from hashlib import sha256
from pathlib import Path
from time import perf_counter

import metric_runtime
if __name__ == "__main__":
    metric_runtime.single_worker()

import dev_roll as d
from geometry_v11 import measure, turn
from geometry_v11.optics import native
from geometry_v11.studio import tracking
from geometry_v11.v19 import acquire, discover_compact, refine
import precision_scenes as optics
import metric_pivot


class Trial(optics.Scene):
    @property
    def dims(self):
        if self.form == "thin":
            return 224., 64., 133.
        if self.form == "tall":
            return 364., 164., 376.
        return 258., 121., 154.


def cases():
    count = 0
    for level, distance in enumerate(optics.DISTANCES):
        for form in ("regular", "thin", "tall", "empty"):
            if form == "tall" and distance < 2000:
                continue
            for material in (("floor",) if form == "empty" else ("print", "weak")):
                count += 1
                first = Trial(distance, material, 0, form, 93900+5*count)
                # The rig, base plane, and center stay fixed by construction.
                second = replace(first, angle=90, seed=first.seed+1)
                inclined = replace(first, angle=(-31 if level%2 else 31), seed=first.seed+2)
                yield first, second, inclined


METHODS = ("front", "side", "inclined", "turn_pair", "pivot", "peak", "assisted",
           "coupled", "coupled_peak")


def fingerprint():
    # Hash the imported acquisition code, never station state or local data.
    import sys
    paths = {Path(src) for src in (__file__, metric_runtime.__file__, metric_pivot.__file__,
                                   optics.__file__, d.__file__, native.__file__, tracking.__file__,
                                   discover_compact.__file__, refine.__file__)}
    for k, mod in tuple(sys.modules.items()):
        if k.startswith(("geometry_v11", "geometry_v10", "udp_contest_v9")):
            if getattr(mod, "__file__", None):
                paths.add(Path(mod.__file__))
    return {p.resolve().relative_to(d.ROOT).as_posix(): sha256(p.read_bytes()).hexdigest()
            for p in paths}


def exposure():
    # Equality-only fields for the original turn.pair duplication checks.
    # These values are never serialized or made to resemble a hardware ID.
    name = object()
    return dict(id=name, tick=name, crc=name, epoch="analytic", cal="analytic")


def single(frames, cam):
    trace = {}
    try:
        raw = acquire.cold(frames, cam, trace=trace, compact=True, temporal_guard=True)
        return acquire.reviewed(raw, frames, "refine").proposal
    except measure.NUMERIC as exc:
        return dict(reason=str(exc)[:72])


def front_observations(frames, cam, identity, notes):
    rows = {}
    try:
        region = metric_pivot.Front.acquire(frames, cam)
    except measure.NUMERIC as exc:
        notes["region"] = str(exc)[:72]
        return rows
    try:
        rows["turn_pair"] = metric_pivot.previous(region, frames, identity)
    except measure.NUMERIC as exc:
        notes["panel"] = str(exc)[:72]
    try:
        rows["pivot"] = metric_pivot.take(region, frames, identity, notes)
    except measure.NUMERIC as exc:
        notes["pivot"] = str(exc)[:72]
    extra = {}
    try:
        rows["peak"] = metric_pivot.take(region, frames, identity, extra, peak=True)
    except measure.NUMERIC as exc:
        extra["veto"] = str(exc)[:72]
    notes["peak"] = extra
    return rows


def pair(first, second, method, cam, audit):
    try:
        key = {"coupled": "pivot", "coupled_peak": "peak"}.get(method, method)
        d.require(key in first and key in second, "missing_explicit_front")
        a, b = first[key], second[key]
        if method in ("coupled", "coupled_peak"):
            solution = metric_pivot.coupled(a, b, cam, confirmed=True)
            audit.update(optical_px=solution["optical_px"], native_px=solution["native_px"])
            return dict(solution["box"], tested_only=True, released=False)
        if method == "turn_pair":
            both = turn.pair(a, b, cam, same_upright_adjacent=True)
        else:
            both = metric_pivot.pair(a, b, cam, confirmed=True)
            audit.update(marker_mm=both["marker_mm"], delta_mm=both["range_delta_mm"])
        audit["common"] = both["common_heights_mm"]
        audit["support_mm"] = both["base_difference_mm"]
        return dict(both["box"], tested_only=True, released=False)
    except measure.NUMERIC as exc:
        return dict(reason=str(exc)[:72])


def trial(groups):
    cam = dict(optics.CAM)
    hold, notes, keys, row = [], {}, [], {}
    for i, field in enumerate(("front", "side", "inclined")):
        frames = next(groups)
        key = d.digest(frames)
        d.require(key not in keys, "duplicate observation")
        keys.append(key)
        start = perf_counter()
        row[field] = single(frames, cam)
        notes[field] = dict(single_ms=1.e3*(perf_counter()-start))
        if i <= 1:
            start = perf_counter()
            hold.append(front_observations(frames, cam, exposure(), notes[field]))
            notes[field]["both_ms"] = 1.e3*(perf_counter()-start)
        d.require(d.digest(frames) == key, "input mutation")
        del frames
    for method in ("turn_pair", "pivot", "peak", "coupled", "coupled_peak"):
        notes[method] = {}
        row[method] = pair(*hold, method, cam, notes[method])
    # Only an explicit second action after an insufficient-view decision.
    # Nothing can override motion, raw evidence or installation vetoes.
    row["assisted"] = (row["pivot"] if row["front"].get("reason") == "missing_views"
                       else row["front"])
    return sha256("".join(keys).encode("ascii")).hexdigest(), dict(row, details=notes)


def main():
    d.require(native.connect(), "build the static geometry kernel first")
    before = fingerprint()
    rows = {}
    for group in cases():
        key, evidence = trial(tuple(optics.frames(s)) for s in group)
        d.require(key not in rows, "duplicated analytic trials")
        rows[key] = evidence
        if len(rows)%4 == 0:
            print("groups", len(rows), "working set MiB", metric_runtime.peak_mib(), flush=True)
    d.require(len(rows) == 24 and before == fingerprint(), "incomplete or mutable trial")
    print("outputs", {m: sum("dims" in r[m] for r in rows.values()) for m in METHODS})
    return d.save("metric_turn_prediction", dict(type="metric_turn_prediction", rows=rows,
                  methods=METHODS, source=before, analytic=True, board=False, blind=False,
                  development_only=True, accuracy_verified=False, peak_mib=metric_runtime.peak_mib()))


if __name__ == "__main__":
    ArgumentParser().parse_args()
    main()
