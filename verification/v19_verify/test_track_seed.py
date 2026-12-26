"""A/B the deferred pass, including competition, flat decals and missing votes."""
import argparse
from itertools import product
from time import perf_counter
from unittest.mock import patch

if __name__ == "__main__":
    from track_limits import restrict
    restrict()

from dev_roll import require, np
from geometry_v11 import measure, field_solve
from geometry_v11.joint import facets
from geometry_v11.v19 import track_seed


def reference(candidates, frames, cam):
    hits = []
    for box, proof in candidates:
        try:
            vote = field_solve.witness(box["corners"], frames, cam)
        except measure.NUMERIC:
            continue
        hits.append((box, dict(proof, observations=vote)))
    return facets.choose(sorted(hits, key=lambda row: -row[1]["score"]))


def result(selector, candidates, frames, camera):
    try:
        box, proof = selector(candidates, frames, camera)[:2]
    except measure.NUMERIC as exc:
        return "rejected", str(exc)
    return "ok", id(box), proof["observations"]


def boundary():
    """The reference and production selectors receive the exact same candidates."""
    metrics = {}
    checked = skipped = total = 0
    used = []

    def votes(name, passing, camera):
        used.append(name)
        require(passing & (1 << name), "missing_native_witness")
        return dict(code=name)

    with patch.object(field_solve, "witness", votes):
        for score, variant, strong, accepted, reverse in product(
                (.7799999, .78, .7800001, 1.), range(5), (False, True),
                range(16), (False, True)):
            candidates = []
            for i in range(4):
                span = (0., .07499, .07501, 0., 0.)[variant] if i == 1 else 0.
                shift = (0., 0., 0., 24.999, 25.)[variant] if i == 1 else 0.
                if i == 3:
                    span = .12
                box = dict(corners=i, dims=[180.*np.exp(span), 90., 110.],
                           xyz=[shift, 0., 1000.], rig_range_mm=1000.)
                proof = dict(score=(1., score, .9, .61)[i],
                             flat_test=dict(gain_px=(2 if i == 0 and not strong else 3)/64.))
                candidates.append((box, proof))
            if reverse:
                candidates.reverse()
            used.clear()
            baseline = result(reference, candidates, accepted, None)
            require(len(used) == 4, "missing reference witness")
            used.clear()
            actual = result(track_seed.adjudicate, candidates, accepted, None)
            require(actual == baseline, (score, variant, strong, accepted, reverse, actual, baseline))
            require(len(set(used)) == len(used), "repeated witness")
            metrics[actual[0] if actual[0] == "ok" else actual[1]] = 1+metrics.get(
                actual[0] if actual[0] == "ok" else actual[1], 0)
            checked += len(used)
            skipped += 4-len(used)
            total += 1
    require({"ok", "competing_solids", "single_plane_explains_corner",
             "no_complete_pair"} == set(metrics) and skipped, "incomplete boundary cases")
    print("candidate selector equivalent", total, metrics, "checked", checked, "skipped", skipped)


def real_arithmetic():
    """Synthetic optical and Q6 render. Replay selector only, no rerun of initialisation."""
    from test_auto_v19 import Scene, DTYPE, acquire, sample
    from geometry_v11.optics import bootstrap
    camera = Scene()
    render = camera.render()
    frames = [np.frombuffer(sample(render, n), DTYPE).reshape(480, 640) for n in range(8)]
    implementation = bootstrap.evaluate
    candidates = []

    def remember(*args):
        fit = implementation(*args)
        candidates.append(fit)
        return fit

    with patch.object(bootstrap, "evaluate", remember):
        state = acquire.cold(frames, camera.cam, uprights=True, temporal_guard=True)
    require(state.trace["source"] == "walls_only" and len(candidates) >= 2, "need competing rows")
    times = [[], []]
    for turn in (0, 1):
        for i in (turn, 1-turn):
            start = perf_counter()
            if i:
                trial, proof, stats = track_seed.adjudicate(candidates, frames, camera.cam)
            else:
                original, detail = reference(candidates, frames, camera.cam)
            times[i].append(1000.*(perf_counter()-start))
        require(trial is original and proof["observations"] == detail["observations"] and
                trial["dims"] == state.proposal["dims"] and stats["witness_skipped"] >= 1,
                "different actual decision or proof")
    print("synthetic measured candidates", len(candidates), stats,
          "witness pass only, ms", np.round(times, 2).tolist())


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--logic-only", action="store_true")
    options = p.parse_args()
    boundary()
    if not options.logic_only:
        real_arithmetic()
