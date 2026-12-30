"""Seal all E97 development predictions before any access to the original grader."""
import argparse
import json
import re
import sys
from time import perf_counter

from surface_runtime import HERE, ROOT, room, start
if __name__ == "__main__":
    start()

from surface_record import ARMS, FIRST, KIND, decisions, need, row, verify
from predict_flex import (d, duel_mv, native, obs, prior, read, registry, tr, ungraded,
                          version as inherited_version)
from geometry_v11.v20 import surface_scale
import landmarks


def destination(key):
    need(re.fullmatch("[a-z0-9_]{1,24}", key), "invalid_run")
    path = HERE/"_runs"/key
    need(path.resolve() == path, "aliased_destination")
    return path


def version():
    v20 = d.CORE/"v20"
    paths = [*HERE.glob("*.py"), v20/"__init__.py", v20/"wire.py", v20/"hd_probe.py"]
    matcher = HERE.parent/"background/landmarks.py"
    need(landmarks.__file__ == str(matcher), "unexpected_detector")
    paths.extend((matcher, HERE.parent/"floor_single/floor_record.py"))
    for name in ("surface_scale", "floor_single", "floor_anchor", "constrained", "still_fast"):
        paths.extend((v20/name).glob("*.py"))
    return {**inherited_version(), **{p.relative_to(ROOT).as_posix(): registry.sha(p)
                                      for p in paths}}


def trial(frames, cam):
    initial, reviewed, base = tr.anchors(frames, dict(cam))

    def validate(model):
        if initial.zones is not None:
            initial.zones.disjoint(model)
        return duel_mv.validate(frames, initial.chart, base, model, initial.evidence,
                                reviewed.proposal["method"])

    candidates, info = surface_scale.trials(frames, cam, base, reviewed, validate, landmarks)
    need(reviewed is None or tr.shape(reviewed.proposal, cam) == base, "modified_anchor")
    record = row(base, candidates, tr.clean(info))
    verify(record, cam)
    return record


def predict(key):
    target = destination(key)
    need(not target.exists() and not sys.flags.no_user_site and sys.dont_write_bytecode
         and ungraded() and "score_surface" not in sys.modules and d.np.__version__ == "2.0.2"
         and d.cv2.getNumThreads() == 1 and native.connect(), "prediction_environment")
    room()
    source = version()
    reference, camera = prior()
    begin = perf_counter()
    records = {}
    for uid, frames, cam in obs.samples():
        room()
        need(ungraded() and uid in reference and uid not in records and cam == camera
             and len(frames) == 8 and d.digest(frames) == uid, "wrong_burst")
        result = trial(frames, dict(cam))
        need(result["refine"] == reference[uid] and d.digest(frames) == uid, "changed_anchor")
        records[uid] = result
        del frames
        if len(records) % 9 == 0:
            print("checked", len(records), room(), flush=True)
    need(set(reference) == set(records) and len(records) == 27
         and source == version() and ungraded(), "incomplete")
    counts = decisions(records)
    packet = dict(kind=KIND, prior=FIRST, development_only=True, publishable=False, board=False,
                  blind=False, arms=ARMS, rows=records, camera=camera, exposures=216, decision=counts,
                  sources=source, peak=room(), seconds=perf_counter()-begin, numpy=d.np.__version__)
    need(len(json.dumps(packet, default=d.plain, allow_nan=False, separators=(",", ":")))
         <= 384*1024, "oversized_prediction")
    target.mkdir(parents=True, exist_ok=False)
    print("decisions", json.dumps(counts, sort_keys=True))
    registry.write(target/"predictions.json", packet)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("key")
    predict(parser.parse_args().key)
