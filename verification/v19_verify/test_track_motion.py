"""Controlled, low-memory synthetic observations. No board or real archive.

This is a synchronous functional test of a *single* already acquired key.
The two controllers get the exact same key and new frame bytes. A repeat
initialisation is deliberately left pending in both controllers to isolate
tracking from slow cold starts. No timing below is a measured camera rate.
"""
from collections import Counter
from concurrent.futures import Future
from contextlib import ExitStack
import json
from time import perf_counter
from unittest.mock import patch

if __name__ == "__main__":
    from track_limits import restrict
    restrict()

from dev_roll import np, require
from test_auto_v19 import (Scene, sample, Receiver, DTYPE, grid, measure,
                           lines, acquire, verify, session)
from geometry_v11.v19 import track_session


def read(blob):
    return np.frombuffer(blob, DTYPE).reshape(480, 640)


class Inputs:
    """A measured key, plus new noise and binocular geometry on every challenge."""
    def __init__(self, rate):
        self.scene = Scene()
        self.rate = rate
        self.fixed = self.scene.render()
        # Pre-render before assigning transport arrival times. Synthetic scene
        # generation is not a network or hardware benchmark.
        self.initial = tuple(sample(self.fixed, 1000+k) for k in range(8))
        driver = Receiver(self.scene.cam, rate)
        for k, blob in enumerate(self.initial):
            driver.emit(blob, k)
        self.key = acquire.initialize(driver.geom, tuple(driver.ring), refinement="refine",
                                      temporal_guard=True)
        require(self.key[0] is not None, self.key[1])
        self.num = 1021

    def emit(self, view, fault=None):
        self.num += 1
        return sample(view, self.num, fault)

    def prepared(self, cls, stack):
        ctrl = cls(Receiver(self.scene.cam, self.rate).geom, grid(), refinement="refine",
                   temporal_guard=True)
        stack.callback(ctrl.close)
        first = Future()
        first.set_result(self.key)
        stack.enter_context(patch.object(ctrl.pool, "submit", side_effect=(first, Future())))
        return ctrl


def wire_types(obs):
    """Enforce ordinary JSON scalars, including probes on weak surfaces."""
    keys = ("native_px", "contour_px", "fold_gain_px")
    require(all(type(obs[k]) is float and np.isfinite(obs[k]) for k in keys),
            "pose residual type")
    require(type(obs["measured"]) is list and 2 <= len(obs["measured"]) <= 3 and
            all(type(n) is int and n >= 0 for n in obs["measured"]), "pose support type")
    require(json.loads(json.dumps(obs, allow_nan=False)) == obs, "evidence serialization")
    return dict(native_px="number", contour_px="number", fold_gain_px="number",
                measured="array<int>", length=len(obs["measured"]))


def check_pose(result, args):
    if "pose" not in result:
        return False
    pose = result["pose"]
    frame = args[0][-1]
    obs = pose["evidence"]
    wire_types(obs)
    require(json.loads(json.dumps(pose, allow_nan=False)) == pose, "pose serialization")
    require(result["state"] == "checking" and "box" not in result, "moving metric leak")
    require(pose["frame"] == pose["measured_frame"] == frame["frame_id"] and
            pose["crc"] == frame["crc32"] and pose["fresh"] and
            not pose["metric_ready"] and pose["frame"] != pose["key_frame"], "old pose")
    require("dims" not in pose and "volume_cm3" not in pose and
            "rig_range_mm" not in pose, "view-only scope")
    require(np.count_nonzero(obs["measured"]) >= 2 and obs["fold_gain_px"] > 2/64 and
            obs["lines"] >= 4 and obs["native_px"] < .3 and obs["contour_px"] < .82,
            "weak pose")
    if pose["source"] == "stereo_reprojection":
        require(obs["pair_count"] >= 4 and obs["flow_px"] < .8, "weak registration")
    return True


def arm(src, stack, baseline):
    driver = Receiver(src.scene.cam, src.rate)
    ctrls = [src.prepared(track_session.Automatic, stack)]
    if baseline:
        ctrls.append(src.prepared(session.Automatic, stack))
    for k in range(11):
        blob = src.initial[k] if k < 8 else src.emit(src.fixed)
        args = driver.emit(blob, k)
        for control in ctrls:
            res = control.update(*args)
            require("pose" not in res, "unverified key")
            if k >= 9:
                verify(res, args, ("live",))
    require(isinstance(ctrls[0].live, track_session.Follow), "key not ready")
    return driver, ctrls


def path(src, commands, label):
    stats = [Counter(), Counter()]
    elapsed, parked, positions = [], [], []
    seen = set()
    with ExitStack() as stack:
        driver, ctrls = arm(src, stack, True)
        for j in range(len(commands)+6):
            moving = j < len(commands)
            if moving:
                dx, yaw, dz = commands[j]
                view = Scene(yaw=yaw).render(dx, dz)
            blob = src.emit(view)
            args = driver.emit(blob, j+11)
            frame = args[0][-1]
            require(frame["crc32"] not in seen, "duplicate synthetic exposure")
            seen.add(frame["crc32"])
            for index, ctrl in enumerate(ctrls):
                before = ctrl.stats["effective_measurements"]
                t = perf_counter()
                result = ctrl.update(*args)
                dt = 1000.*(perf_counter()-t)
                state = result["state"]
                shown = check_pose(result, args)
                tag = "move" if moving else "settle"
                stats[index][tag+"_remeasured"] += ctrl.stats["effective_measurements"]-before
                stats[index][tag+"_"+("pose" if shown else state)] += 1
                if moving:
                    require(state != "live", "moving dimensions")
                if shown:
                    pose = result["pose"]
                    p = np.asarray(pose["corners"])
                    expect = lines.projection(p, src.scene.cam)
                    require(np.allclose([pose["left"], pose["right"]], expect) and
                            np.allclose(p.mean(0), pose["xyz"]), "misprojected pose")
                    if moving:
                        positions.append(np.mean(expect[..., 0]))
                if state == "live":
                    verify(result, args, ("live",))
                if index == 0:
                    (elapsed if moving else parked).append(dt)
        report = ctrls[0].report()
        print(label, "epoch", driver.geom.wire.epoch, "keys", report["counts"]["track_keys"],
              "frames", len(seen), "motion", dict(stats[0]), "original", dict(stats[1]))
        print("moving service ms P50/P95/max", np.round(np.percentile(elapsed, [50, 95, 100]), 2),
              "parked service", np.round(np.percentile(parked, [50, 95]), 2),
              "routes", report["routes"])
        if label == "slide":
            require(len(positions) >= .90*len(commands) and
                    np.ptp(positions) > 86. and np.all(np.diff(positions) > 0.), "no continuous slide")
        else:
            require(len(positions) >= .75*len(commands), "weak pose coverage")
        require(stats[0]["settle_live"] >= 3 and stats[1]["settle_live"] == 0,
                "did not remeasure at destination")
        # A hand or removal must withdraw both products on the first exposure.
        for fault in ("occlusion", "empty"):
            if fault == "occlusion":
                # Put the patch inside the *current* visible disparity
                # footprint, even if the parcel has crossed the whole image.
                frame = read(src.emit(view)).copy()
                y, x = np.rint(np.median(np.nonzero(frame["disp_q"] < 6144), axis=1)).astype(int)
                for name in ("raw_left", "raw_right", "left", "right"):
                    frame[name][y-18:y+18, x-18:x+18] = 31
                blob = frame.tobytes()
            else:
                blob = src.emit(src.scene.empty)
            args = driver.emit(blob, args[0][-1]["frame_id"]+1)
            out = ctrls[0].update(*args)
            require("pose" not in out and "box" not in out, "stale settled pose")


def replacements(src, anchor, moving, fault):
    if fault == "old_pair":
        return anchor
    if fault == "empty":
        return src.emit(src.scene.empty)
    if fault in ("local", "close_patch", "nearer", "flat", "no_depth",
                 "no_confidence", "occlusion", "right"):
        return src.emit(moving, fault)
    old = read(anchor)
    image = read(src.emit(moving)).copy()
    if fault in ("held_left", "held_right"):
        name = fault[5:]
        image[name] = old[name]
        image["raw_"+name] = old["raw_"+name]
    if fault in ("old_depth", "wrong_right", "wrong_left"):
        other = read(src.emit(src.fixed))
        for key in (("disp_q", "conf") if fault == "old_depth" else
                    ("right", "raw_right") if fault == "wrong_right" else ("left", "raw_left")):
            image[key] = other[key]
    if fault == "affine":
        # Fit a flat alternative directly to the simulated Q6 measurements.
        q = image["disp_q"]
        y, x = np.nonzero(q < 6144)
        a = np.column_stack([x, y, np.ones(len(x))])
        q[y, x] = np.rint(a@np.linalg.lstsq(a, q[y, x], rcond=None)[0])
    if fault == "thin_strip":
        # High confidence only along a narrow stripe, with no transverse span.
        q = image["disp_q"]
        _, x = np.nonzero(q < 6144)
        outside = abs(np.arange(q.shape[1])-np.median(x)) > 8.
        q[:, outside] = 65535
        image["conf"][:, outside] = 0
    if fault in ("horizontal", "vertical"):
        for name in ("raw_right", "right"):
            image[name] = np.roll(image[name], 4 if fault == "horizontal" else 3,
                                  axis=1 if fault == "horizontal" else 0)
    if fault == "split_exposure":
        for name in ("raw_left", "left"):
            image[name][:240] = old[name][:240]
    if fault == "no_appearance":
        for name in ("raw_left", "raw_right", "left", "right"):
            image[name] = 133
    return image.tobytes()


def counterexamples(src):
    moving = Scene(yaw=36.).render(18., 4.)
    displaced = Scene().render(12.)
    verdicts = Counter()
    faults = ("occlusion", "local", "close_patch", "empty", "right", "flat", "no_depth",
              "no_confidence", "nearer", "held_right", "held_left", "old_pair",
              "old_depth", "wrong_left", "wrong_right", "affine", "skew", "age",
              "segment", "detached", "meta", "gap", "thin_strip", "horizontal",
              "vertical", "split_exposure", "no_appearance")
    for fault in faults:
        with ExitStack() as stack:
            driver, (ctrl,) = arm(src, stack, False)
            before = src.emit(displaced)
            args = driver.emit(before, 11)
            require(check_pose(ctrl.update(*args), args), "missing positive "+fault)
            current = replacements(src, before, moving, fault)
            options = {"skew": dict(skew=1.5), "age": dict(age=.31),
                       "segment": dict(segment=2)}.get(fault, {})
            ring, meta, data = driver.emit(current, 13 if fault == "gap" else 12, **options)
            if fault == "meta":
                meta["frame"]["id"] += 1
            if fault == "detached":
                data = measure.planes(ring[-2])
            outcome = ctrl.update(ring, meta, data)
            require("pose" not in outcome and "box" not in outcome, ("side-channel leak", fault))
            verdicts[outcome.get("reason", outcome["state"])] += 1
    print("retracted on all", len(faults), "first invalid exposures", dict(verdicts))


def old_key(src):
    """The post-seed optical key is protected beyond the 64-pair history."""
    with ExitStack() as stack:
        driver, (ctrl,) = arm(src, stack, False)
        key = next(f for f in driver.ring if f["frame_id"] == ctrl.live.key)
        for n in range(11, 76):
            args = driver.emit(src.emit(src.fixed), n)
            verify(ctrl.update(*args), args, ("live",))
        require(not any(row.number == key["frame_id"] for row in ctrl.recent), "history too short")
        replay = read(src.emit(src.fixed)).copy()
        for name in ("left", "raw_left"):
            replay[name] = key[name]
        args = driver.emit(replay.tobytes(), 76)
        result = ctrl.update(*args)
        verify(result, args, ("lost",))
        require(result.get("reason") == "not_a_new_frame" and "pose" not in result,
                "aged-out key accepted as a fresh observation")
        print("rejected a replayed key eye after 65 independent subsequent exposures")


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--rate", choices=(42, 30), type=int, default=42)
    parser.add_argument("--part", choices=("trajectory", "faults", "history", "all"), default="all")
    args = parser.parse_args()
    source = Inputs(args.rate)
    if args.part in ("trajectory", "all"):
        path(source, [(j, 34., 0.) for j in range(5, 121, 5)], "slide")
        path(source, [(3.*j, 34.+j*.45, 1.5*j) for j in range(1, 21)], "turn")
    if args.part in ("faults", "all"):
        counterexamples(source)
    if args.part == "history":
        old_key(source)
    print("PASS current-only pose on analytical exposures, not measured capture FPS")
