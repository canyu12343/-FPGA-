"""Single-threaded E97 development predictor. No reader or output directory switches."""
import argparse
import json
import re
import sys
from time import perf_counter

from runtime import HERE, ROOT, room, start
if __name__ == "__main__":
    start()

from ledger import ARMS, FIRST, KIND, decisions, need, row, verify
from predict_flex import (d, duel_mv, native, obs, prior, read, registry, tr, ungraded,
                          version as inherited_version)
from geometry_v11.v20 import occlusion_edge as edge


def destination(key):
    need(re.fullmatch("[a-z0-9_]{1,24}", key), "invalid_run")
    path = HERE / "_runs" / key
    need(path.resolve() == path, "aliased_destination")
    return path


def version():
    local = [*HERE.glob("*.py"), *(d.CORE/"v20/occlusion_edge").glob("*.py"),
             *(d.CORE/"v20/resection").glob("*.py"), d.CORE/"v20/__init__.py"]
    return {**inherited_version(),
            **{p.relative_to(ROOT).as_posix(): registry.sha(p) for p in local}}


def trial(frames, cam):
    initial, reviewed, base = tr.anchors(frames, dict(cam))
    evidence = initial.evidence if initial is not None and reviewed is not None else None

    def validate(model):
        if initial.zones is not None:
            initial.zones.disjoint(model)
        return duel_mv.validate(frames, initial.chart, base, model, evidence,
                                reviewed.proposal["method"])

    proposals, info = edge.trials(frames, cam, base, evidence, validate)
    need(reviewed is None or tr.shape(reviewed.proposal, cam) == base, "modified_anchor")
    record = row(base, proposals, tr.clean(info))
    verify(record, cam)
    return record


def predict(key):
    folder = destination(key)
    need(not folder.exists() and not sys.flags.no_user_site and sys.dont_write_bytecode
         and ungraded() and "score_edge" not in sys.modules and d.np.__version__ == "2.0.2"
         and d.cv2.getNumThreads() == 1 and native.connect(), "prediction_environment")
    room()
    start_time = perf_counter()
    source = version()
    reference, camera = prior()
    records = {}
    for uid, frames, cam in obs.samples():
        room()
        need(ungraded() and uid in reference and uid not in records and cam == camera
             and len(frames) == 8 and d.digest(frames) == uid, "wrong_burst")
        result = trial(frames, dict(cam))
        need(result["refine"] == reference[uid] and d.digest(frames) == uid, "changed_record")
        records[uid] = result
        del frames
        if len(records) % 9 == 0:
            print("checked", len(records), room(), flush=True)
    need(set(records) == set(reference) and len(records) == 27
         and source == version() and ungraded(), "incomplete")
    counts = decisions(records)
    doc = dict(kind=KIND, prior=FIRST, development_only=True, publishable=False, board=False,
               blind=False, arms=ARMS, camera=camera, rows=records, decision=counts, exposures=216,
               peak=room(), sources=source, seconds=perf_counter()-start_time, numpy=d.np.__version__)
    need(len(json.dumps(doc, default=d.plain, allow_nan=False, separators=(",", ":")))
         <= 384*1024, "oversized_prediction")
    folder.mkdir(parents=True, exist_ok=False)
    print("decisions", json.dumps(counts, sort_keys=True))
    registry.write(folder/"predictions.json", doc)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("key")
    predict(parser.parse_args().key)
