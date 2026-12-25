"""Stationary refit regression and negative controls with only recorded development pixels.

The eight-frame seeds and positive frames overlap. This measures replay
coverage and computational latency, not a held-out temporal success rate.
"""
from collections import Counter
from pathlib import Path
import argparse
import time
from dev_pixels import ROOT, RESULTS, require, sha, stamp, store, cv2, np
from geometry_v11 import field_corner, field_rim, measure as m
from geometry_v11.joint import current
from geometry_v11.studio.stream import quantiles
from joint_predict import roster, previous
from joint_score import sealed


def sources():
    return dict(bench=sha(Path(__file__)), fit=sha(Path(current.__file__)))


def run(prediction):
    version = sources()
    cv2.setNumThreads(1)
    data, early, table, _, empty, origin = sealed(prediction)
    cache, controls, rejected, accepted = {}, Counter(), Counter(), Counter()
    positive_times, attempts, raw_output = [], [], {}
    all_runs = []
    for key, frames, cam, _ in roster():
        item = data[key]
        require(previous.first.data_hash(frames) == item["sensor_sha256"], "changed input")
        cache[key] = m.planes(frames[-1])
        initial = item["unassisted"]
        if "dims" not in initial:
            rejected["no_initialization"] += 1
            continue
        support = item["floor"]
        chart = field_corner.Chart((support["normal"], support["height_mm"]), cam)
        try:
            engine = current.Refit(chart, field_rim.data8(frames)[:2],
                                   *field_corner.observed(frames), initial)
        except m.NUMERIC as exc:
            rejected["initial_"+str(exc)] += 1
            continue
        all_runs.append((key, engine))
        samples = []
        for f in frames:
            left, right, q, conf = m.planes(f)
            start = time.perf_counter()
            try:
                box = engine.update((left, right), q, conf)
            except m.NUMERIC as exc:
                rejected["frame_"+str(exc)] += 1
                samples.append(dict(reason=str(exc)))
            else:
                positive_times.append(1000.*(time.perf_counter()-start))
                require(box["fresh"] and box["accuracy_verified"] is False, "incorrect output class")
                samples.append(dict(dims=box["dims"], range_mm=box["rig_range_mm"],
                                    evidence=box["evidence"]))
                accepted[key] += 1
            attempts.append(1000.*(time.perf_counter()-start))
        raw_output[key] = samples
    require(set(cache) == set(data) and len(empty) == 6, "incomplete roster")
    false = Counter()

    def challenge(label, engine, eyes, q, conf):
        controls[label] += 1
        try:
            engine.update(eyes, q, conf)
        except m.NUMERIC:
            return
        false[label] += 1

    for key, engine in all_runs:
        left, right, q, conf = cache[key]
        challenge("right_missing", engine, (left, np.zeros_like(right)), q, conf)
        challenge("left_missing", engine, (np.zeros_like(left), right), q, conf)
        challenge("invalid_range", engine, (left, right), np.full_like(q, 65535), conf)
        challenge("no_confidence", engine, (left, right), q, np.zeros_like(conf))
        challenge("offset_range", engine, (left, right), (q+96).astype("u2"), conf)
        for k, (l2, r2, d2, c2) in cache.items():
            if key == k:
                continue
            challenge("empty" if k in empty else "change", engine, (l2, r2), d2, c2)
            challenge("other_right", engine, (left, r2), q, conf)
            challenge("other_range", engine, (left, right), d2, c2)
    totals = {}
    for name, pool in (("measured", set(table)-empty), ("earlier", set(early))):
        counts = [accepted[k] for k in pool]
        totals[name] = dict(groups=len(pool), one_or_more=sum(n > 0 for n in counts),
                            entire=sum(n == 8 for n in counts), fresh=sum(counts), complete=8*len(pool))
    require(version == sources(), "refit changed during test")
    report = dict(inputs=origin, source=version, totals=totals, rejected=dict(rejected),
                  controls=dict(controls), false=dict(false), accepted_ms=quantiles(positive_times),
                  attempts_ms=quantiles(attempts), matched=len(accepted), data=raw_output,
                  overlap_with_seed=True, live=False, blind_opened=False, stored_images=False)
    result = RESULTS/("refit_"+stamp()+".json")
    print(result.name, store(result, report))
    print(totals, dict(rejected), quantiles(positive_times))
    print("controls", dict(controls), "false", dict(false))
    require(not false and not set(accepted).intersection(empty), "false positive challenge")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("prediction")
    run(p.parse_args().prediction)
