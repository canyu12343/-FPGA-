"""Read the pinned E97 numerical prediction only. Emit aggregate counts only."""
from collections import Counter
from hashlib import sha256
import json
from time import perf_counter
from types import SimpleNamespace

if __package__:
    from . import _runtime as runtime
else:
    import _runtime as runtime
if __name__ == "__main__":
    runtime.restrict()
import numpy as np
from geometry_v11 import measure
from geometry_v11.optics.projective import Pose
from geometry_v11.panels import need, Rejected
from geometry_v11.quality import pose_advice as q, replicate
from geometry_v11.v20 import aimed, first_view, multiview, tour, turn_compare
from geometry_v11.v20.first_view import printed as trial


PIN = "32edc8ec8cd0386f795af6096f7471ecf3adb0039b61836c448b430a5dae808f"


def records():
    path = runtime.ROOT/".sim_out/v20/registration/first01/predictions.json"
    stamp = path.with_suffix(".sha256")
    need(path.resolve() == path and stamp.resolve() == stamp, "aliased_prediction")
    payload = path.read_bytes()
    need(sha256(payload).hexdigest() == PIN == stamp.read_text("ascii").strip(),
         "wrong_prediction")
    doc = json.loads(payload)
    need(doc["kind"] == "v20_photometric_registration" and doc["development_only"] is True
         and doc["fit"]["publishable"] is False and doc["operator_confirmed"] is False
         and doc["checked_exposures"] == 216 and len(doc["rows"]) == 27
         and doc["accuracy_verified"] is doc["blind"] is doc["board"] is False,
         "not_ungraded_development")
    cam = doc["camera"]
    for row in doc["rows"].values():
        model = row["refine"]
        if "dims" not in model:
            yield None, cam
            continue
        box = measure.geometry(model["dims"], model["corners"], cam, model["xyz"])
        need(model["accuracy_verified"] is False and all(
            np.allclose(model[k], box[k]) for k in ("dims", "corners", "xyz",
                                                   "rig_range_mm", "volume_cm3")),
            "changed_geometry")
        yield np.asarray(model["corners"], float), cam


def shape(points, cam):
    pose = Pose.read(points, cam)
    order = [1, 2, 0] if pose.side[1] >= pose.side[2] else [2, 1, 0]
    vector = pose.center - [.5*cam["baseline_mm"], 0., 0.]
    distance = np.linalg.norm(vector)
    return replicate.Measurement(tuple(pose.side[order]),
                                 tuple(abs(pose.axes[order] @ vector)/distance), distance)


def entry(points, cam, sample, printed):
    if printed:
        return trial.start(points, cam, sample)
    try:
        aimed.check_view(points, cam, sample)
        direct = aimed.plan(points, cam, [sample])
    except Rejected as exc:
        need(str(exc) in ("aim_outside", "aim_two_walls", "aim_support"), "malformed_view")
        direct = None
    if direct is not None:
        return "direct", None
    cue = first_view.suggest(points, cam, sample)
    return ("setup" if cue else "absent"), cue


def formal_starts(points, cam, sample, cue):
    if cue is None:
        yield points, sample
        return
    pose = Pose.read(points, cam)
    rotated = pose.center+q.turn(pose.points()-pose.center, pose.axes[0])
    safe, sign, *_ = q.sweep(points, cam, [sample])
    turn = cue["angle_deg"]*(1 if cue["away"] == "right" else -1)
    r = int(cue["tolerance_deg"]/q.STEP)
    low, high = cue["stop_deg"]
    for k in q.LIMIT+int(turn/q.STEP)+np.arange(-r, r+1):
        p = rotated[k]
        actual = shape(p, cam)
        need(safe[k] and sign[k] and low-aimed.EPS <= multiview.bearing(actual) <= high+aimed.EPS
             and abs(aimed.delta(points, p, cam)-turn) <= cue["tolerance_deg"]+aimed.EPS,
             "wrong_setup")
        yield p, actual


def confirm(points, cam, sample):
    """Rebuild the deployed printed planner independently at each actual A.

    The old endpoint policy is the oracle, including its broad-first rule.
    Recheck all B landings against its separate C command tables. No setup
    source labels, folded planning table or proposed policy enter here.
    """
    aimed.check_view(points, cam, sample)
    view = SimpleNamespace(visit=SimpleNamespace(shape=sample, corners=points))
    target = turn_compare.same_panels([view], cam)
    if target is None:
        return 0
    arc = tour.Arc(points, cam, [sample])
    p = Pose.read(points, cam)
    # Compare the two actual optical half-spaces at both physical eyes.
    # Occluded/edge-on walls cannot be used as a same-side witness.
    eyes = np.array([[0., 0., 0.], [cam["baseline_mm"], 0., 0.]])
    dot = tour._rotation(p)[:, 1:] @ (p.center-eyes).T
    arc.witness &= (dot*dot[tour.ZERO] > 0.).all(axis=(1, 2))
    r = int(target.tolerance/q.STEP)
    b = tour.ZERO+int(target.turn/q.STEP)+np.arange(-r, r+1)
    need(arc.witness[b].all() and np.min(arc.width[b]) >= q.MIN_SPAN
         and np.min(arc.separation[b]) >= multiview.MIN_SEPARATION,
         "second_changed_wall")
    widths, _ = arc.options(b, radius=r)
    if arc.nearly:
        widths[:, np.abs(tour.COMMANDS)+target.tolerance >= 25] = 0.
    need((widths.max(1) >= q.MIN_SPAN).all(), "third_unreachable")
    return len(b)


def run():
    count = Counter()
    times = {"original": [], "printed": []}
    for points, cam in records():
        runtime.room()
        count["total"] += 1
        if points is None:
            count["absent_geometry"] += 1
            continue
        sample = shape(points, cam)
        valid = []
        for name in times:
            start = perf_counter()
            state, cue = entry(points, cam, sample, name == "printed")
            times[name].append(1000.*(perf_counter()-start))
            count[name+"_"+state] += 1
            passed = state != "absent"
            if cue:
                count[name+"_setup_tol_"+str(cue["tolerance_deg"])] += 1
            if passed:
                for p, observed in formal_starts(points, cam, sample, cue):
                    runtime.room()
                    n = confirm(p, cam, observed)
                    count[name+"_A_all"] += 1
                    count[name+"_A_printed"] += int(n > 0)
                    count[name+"_B_with_C"] += n
                    passed &= n > 0
                if name == "printed":
                    need(passed, "unsupported_printed_advice")
            count[name+"_all_landings_printed"] += int(passed)
            if passed:
                count[name+"_printed_"+state] += 1
            valid.append(passed)
        count[("both", "lost", "gained", "neither")[
            2*(not valid[0])+(not valid[1])]] += 1
    need(count["total"] == 27 and count["absent_geometry"] == 8, "wrong_roster")
    need(count["original_direct"] == 6 and count["original_setup"] == 8,
         "baseline_changed")
    need(count["lost"] == 0, "lost_route")
    print(json.dumps(dict(counts=dict(count), lost=count["lost"], gained=count["gained"],
                          entry_ms_p50_p95={name: np.round(np.percentile(vals, [50, 95]), 2).tolist()
                                            for name, vals in times.items()},
                          memory=runtime.peak(), diagnostic_only=True, accuracy_verified=False),
                     sort_keys=True, allow_nan=False))


if __name__ == "__main__":
    run()
