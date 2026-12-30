"""Independent, serial prediction. Only the registered E97 stream is admitted."""
import argparse
import json
from pathlib import Path
import re
import sys
from time import perf_counter

from _serial import HERE, ROOT, room, start
if __name__ == "__main__":
    start()

from contract import ARMS, FIRST, KIND, decisions, need, row, verify_row
import observations as obs
from observations import d, native, tr, ungraded
import predict as registry
import duel_mv
from geometry_v11.v20.flex_face import solver


def destination(key):
    need(re.fullmatch("[a-z0-9_]{1,24}", key), "invalid_run")
    dest = HERE / "_runs" / key
    need(dest.resolve() == dest, "aliased_destination")
    return dest


def read(path, pin):
    receipt = path.with_suffix(".sha256")
    need(path.resolve() == path and receipt.resolve() == receipt, "aliased_record")
    need(registry.sha(path) == pin == receipt.read_text("ascii").strip(), "changed_seal")
    blob = path.read_bytes()
    from hashlib import sha256
    need(sha256(blob).hexdigest() == pin, "changed_during_read")
    return json.loads(blob)


def prior():
    doc = read(ROOT / ".sim_out/v20/registration/first01/predictions.json", FIRST)
    need(doc["kind"] == "v20_photometric_registration" and doc["development_only"] is True
         and doc["fit"]["publishable"] is doc["operator_confirmed"] is doc["board"] is False
         and doc["accuracy_verified"] is doc["blind"] is False and doc["checked_exposures"] == 216
         and len(doc["rows"]) == 27, "invalid_prior")
    return {uid: record["refine"] for uid, record in doc["rows"].items()}, doc["camera"]


def version():
    local = [*HERE.glob("*.py"), HERE.parent / "real_rim/memory_guard.py",
             *(d.CORE / "v20/flex_face").glob("*.py"), d.CORE / "v20/face_consensus/__init__.py",
             ROOT / "verification/v11_verify/field_terminal_score.py",
             tr.grid_cache.MODULE, tr.grid_cache.STAMP, *tr.control.cold_kernel.paths()]
    return {**registry.sources(), **{p.relative_to(ROOT).as_posix(): registry.sha(p) for p in local}}


def trial(frames, cam):
    initial, reviewed, base = tr.anchors(frames, dict(cam))
    def validate(model):
        return duel_mv.validate(frames, initial.chart, base, model, initial.evidence,
                                reviewed.proposal["method"])
    accepted, status = solver.trials(initial, reviewed, validate)
    need(reviewed is None or tr.shape(reviewed.proposal, cam) == base, "modified_anchor")
    record = row(base, accepted, tr.clean(status))
    verify_row(record)
    return record


def run(key):
    target = destination(key)
    need(not target.exists() and not sys.flags.no_user_site and sys.dont_write_bytecode
         and ungraded() and "score_flex" not in sys.modules and d.np.__version__ == "2.0.2"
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
    need(set(reference) == set(records) and source == version() and ungraded(), "incomplete")
    summary = decisions(records)
    doc = dict(kind=KIND, development_only=True, publishable=False, board=False, blind=False,
               arms=ARMS, rows=records, camera=camera, prior=FIRST, exposures=216, decision=summary,
               sources=source, peak=room(), seconds=perf_counter()-begin, numpy=d.np.__version__)
    need(len(json.dumps(doc, default=d.plain, allow_nan=False)) < 2**20, "oversized_record")
    print("decisions", json.dumps(summary, sort_keys=True))
    target.mkdir(parents=True, exist_ok=False)
    registry.write(target/"predictions.json", doc)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("key")
    run(parser.parse_args().key)
