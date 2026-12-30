"""Read only the authorized E97 stream. Never import grading code here."""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import re
import sys
from time import perf_counter

from resources_e97 import HERE, ROOT, room, start
if __name__ == "__main__":
    start()

import observations
from observations import d, native, tr, ungraded
import duel_mv
import landmarks
import refit
import rig
from geometry_v11 import measure

ARMS = ("refine", "probe", "verified", "supported", "carry")
PRIOR = "32edc8ec8cd0386f795af6096f7471ecf3adb0039b61836c448b430a5dae808f"
PROTOCOL = "e97_crossfit_relative_rotation_v1"
np = d.np
need = d.require


def destination(run):
    need(re.fullmatch("[a-z0-9_]{1,24}", run), "bad_key")
    p = ROOT / ".sim_out/v20/center_ray" / run
    need(p.resolve() == p, "redirected_path")
    return p


def save(path, obj):
    raw = json.dumps(obj, ensure_ascii=True, sort_keys=True, default=d.plain,
                     allow_nan=False, separators=(",", ":")).encode("ascii")
    need(len(raw) < 2**20, "oversized_record")
    digest = sha256(raw).hexdigest()
    tag = path.with_suffix(".sha256")
    need(path.resolve() == path and tag.resolve() == tag and not tag.exists(), "bad_output")
    with path.open("xb") as writer:
        writer.write(raw)
    with tag.open("x", encoding="ascii") as writer:
        writer.write(digest + "\n")
    print("sealed", path.name, digest, flush=True)
    return digest


def read(path, expected):
    tag = path.with_suffix(".sha256")
    need(path.resolve() == path and tag.resolve() == tag, "redirected_input")
    raw = path.read_bytes()
    need(sha256(raw).hexdigest() == expected == tag.read_text("ascii").strip(), "changed_input")
    return json.loads(raw)


def reference():
    p = read(ROOT / ".sim_out/v20/registration/first01/predictions.json", PRIOR)
    need(p["kind"] == "v20_photometric_registration" and p["development_only"] is True
         and p["fit"]["publishable"] is p["operator_confirmed"] is p["board"] is False
         and p["accuracy_verified"] is p["blind"] is False
         and p["checked_exposures"] == 216 and len(p["rows"]) == 27, "unrecognized_prior")
    return {k: r["refine"] for k, r in p["rows"].items()}, p["camera"]


def sources():
    return d.version(*HERE.glob("*.py"), Path(landmarks.__file__), Path(observations.__file__),
                     Path(tr.__file__), Path(duel_mv.__file__), Path(tr.control.__file__),
                     HERE.parent / "real_rim/memory_guard.py", d.DRIVER / "grade.py",
                     native.SO, native.TAG, tr.grid_cache.MODULE, tr.grid_cache.STAMP,
                     *tr.control.cold_kernel.paths(), *(ROOT / "verification/v11_verify" / name
                     for name in ("field_lab_score.py", "field_terminal_score.py")))


def stream(models, cam):
    seen = set()
    room(inside=True)
    for uid, frames, camera in observations.samples():
        room(inside=True)
        need(ungraded() and cam == camera and uid in models and uid not in seen
             and len(frames) == 8 and d.digest(frames) == uid, "packet_binding")
        seen.add(uid)
        yield uid, frames
        need(ungraded() and uid == d.digest(frames), "modified_exposure")
        del frames
    need(len(seen) == len(models) == 27, "incomplete_roll")


def background(models, cam):
    # The target's own landmarks are reserved for validation. No descriptor,
    # image or feature coordinates are written to disk.
    features = {}
    for uid, frames in stream(models, cam):
        prior = models[uid]
        # landmarks.extract tests for the existence of "dims" and uses only
        # the two projections. Do not pass metric values even for exclusion.
        mask = (dict(dims=None, left=prior["left"], right=prior["right"])
                if "dims" in prior else {})
        a = landmarks.extract(frames[:4], mask, cam)
        b = landmarks.extract(frames[4:], mask, cam)
        features[uid] = rig.tracks(a, b)
        del frames, a, b
    return features


def camera_fit(cam, others, held, base):
    diag = dict(matches=len(held))
    params = None
    try:
        test = rig.crossfit(others, cam)
        if len(held):
            diag.update(before=rig.med(rig.NOMINAL, [held], cam),
                        after=rig.med(test.model, [held], cam))
        if "dims" in base:
            shifts = test.displacement(np.asarray(base["corners"]), cam)
            diag.update(verdict=test.verdict(shifts),
                        magnitude=float(np.median(abs(shifts[0]))),
                        spread=float(np.max(np.ptp(shifts, axis=0))) if len(shifts) == 3 else None)
            params = [test.model.rotation.tolist(), test.model.direction.tolist()]
    except measure.NUMERIC as exc:
        diag["rig_reason"] = str(exc)[:90] or "no_rig"
    return dict(params=params, diagnostic=tr.clean(diag))


def predict(frames, cam, camera):
    # Only anonymous numerical observations and calibration enter the solvers.
    diag = camera["diagnostic"]
    _, state, base = tr.anchors(frames, dict(cam))
    record = dict(refine=base, carry=base)
    refused = dict(reason="no_model" if state is None else diag.get("rig_reason", "no_candidate"))
    if state is not None and camera["params"] is not None:
        model = rig.Rig(*map(np.asarray, camera["params"]))
        need(model.rotation.shape == (3, 3) and model.direction.shape == (3,)
             and np.allclose(model.rotation @ model.rotation.T, np.eye(3))
             and np.linalg.det(model.rotation) > .999 and np.isclose(np.linalg.norm(model.direction), 1.)
             and model.direction[0] > .999, "invalid_perturbation")
        try:
            verdict = diag["verdict"]
            probe = tr.shape(refit.solve(state, model), cam)
            record["probe"] = probe
            # Use the original nominal camera and all current pixels for acceptance.
            clean = duel_mv.validate(frames, state.chart, base, probe, state.evidence,
                                     state.proposal["method"])
            record["verified"] = clean
            if verdict == "supported":
                record["supported"] = record["carry"] = clean
            else:
                refused = dict(reason=verdict)
        except measure.NUMERIC as exc:
            refused = dict(reason=str(exc)[:90] or "no_candidate")
        need(tr.shape(state.proposal, cam) == base, "modified_baseline")
    for k in ARMS[1:-1]:
        record.setdefault(k, refused)
    record["diagnostic"] = tr.clean(diag)
    return record


def stage(dest, old, cam, frozen):
    all_xy = background(old, cam)
    print("background", sum(map(len, all_xy.values())), room(inside=True), flush=True)
    cases = {}
    for uid, held in all_xy.items():
        room(inside=True)
        others = [xy for token, xy in all_xy.items() if token != uid]
        need(len(others) == 26, "held_group")
        cases[uid] = camera_fit(cam, others, held, old[uid])
    need(frozen == sources() and ungraded() and set(cases) == set(old), "incomplete_rig")
    peak = room(inside=True)
    dest.mkdir(parents=True, exist_ok=False)
    return save(dest / "background.json", dict(protocol=PROTOCOL, prior=PRIOR, exposures=216,
                cases=cases, sources=frozen, publishable=False, peak=peak))


def checked_stage(dest, digest, frozen, old):
    data = read(dest / "background.json", digest)
    need(data["protocol"] == PROTOCOL and data["prior"] == PRIOR and data["exposures"] == 216
         and data["sources"] == frozen and data["publishable"] is False
         and set(data["cases"]) == set(old) and ungraded(), "wrong_rig_stage")
    return data["cases"]


def run(key, resume=None):
    dest = destination(key)
    need((not dest.exists() or resume) and not (dest / "predictions.json").exists()
         and not sys.flags.no_user_site and sys.dont_write_bytecode
         and ungraded() and "score_center" not in sys.modules and np.__version__ == "2.0.2"
         and d.cv2.getNumThreads() == 1 and native.connect(), "prediction_only")
    frozen = sources()
    old, cam = reference()
    if not resume:
        resume = stage(dest, old, cam, frozen)
        room()
    cameras = checked_stage(dest, resume, frozen, old)
    t0 = perf_counter()
    rows = {}
    for uid, frames in stream(old, cam):
        row = predict(frames, dict(cam), cameras[uid])
        need(row["refine"] == old[uid], "changed_refine")
        rows[uid] = row
        del frames
    need(frozen == sources() and ungraded() and set(rows) == set(old)
         and cameras == checked_stage(dest, resume, frozen, old), "unsealed")
    for k in ARMS:
        print(k, dict(Counter(v[k].get("reason", "model") for v in rows.values())))
    meta = [row["diagnostic"] for row in rows.values()]
    print("transfer", dict(Counter(r.get("verdict") for r in meta)))
    print("held_out_better", sum(r["after"] < r["before"] for r in meta if "after" in r))
    for name in ("before", "after", "magnitude", "spread"):
        data = [v[name] for v in meta if v.get(name) is not None]
        print(name, len(data), d.summary(data))
    peak = room(inside=True)
    print("memory", peak)
    save(dest / "predictions.json", dict(protocol=PROTOCOL, arms=ARMS, rows=rows, prior=PRIOR,
         sources=frozen, development_only=True, publishable=False, board=False, blind=False,
         exposures=216, numpy=np.__version__, refit_s=perf_counter() - t0, peak=peak,
         stage_digest=resume))


if __name__ == "__main__":
    parser = ArgumentParser()
    parser.add_argument("key")
    parser.add_argument("--resume")
    run(**vars(parser.parse_args()))
