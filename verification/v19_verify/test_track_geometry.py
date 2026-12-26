"""Independent arithmetic checks for the optional per-exposure pose path."""
from contextlib import ExitStack
from dataclasses import replace

if __name__ == "__main__":
    from track_limits import restrict
    restrict()

from dev_roll import np, require
from test_track_motion import Inputs, arm, read, check_pose
from test_auto_v19 import measure, Scene, verify
from geometry_v11.joint import bundle
from geometry_v11.optics import projective as pg
from geometry_v11.v19.track_remeasure import fold_evidence


def planar_alternative():
    """A strong image crease cannot rescue a single planar disparity field."""
    yy, xx = np.mgrid[0:42:3, 0:132:3]
    x, y = xx.ravel(), yy.ravel()
    face = 1+(x >= 66).astype(int)
    use = np.ones(len(x), bool)
    affine = 9.+x*.004+y*.010
    crease = -.021*np.abs(x-64.)
    predicted = affine+crease
    rng = np.random.default_rng(7113)
    error = rng.normal(size=len(x))*.025
    observed = np.rint((predicted+error)*64.)/64.
    positive = fold_evidence(x, y, face, predicted, observed, use)
    require(positive > 2./64., "missing positive")
    # One interleaved subset has a real fold, the other is flat. The
    # in-sample gain can look high, but it cannot transfer to new rays.
    half = observed.copy()
    for k in (1, 2):
        ids = np.flatnonzero(face == k)[::2]
        half[ids] = affine[ids]
    bad = dict(plain=(predicted, affine, use),
               noisy_plane=(predicted, affine+error, use),
               reversed_fold=(predicted, affine-crease+error, use),
               near_zero=(affine+crease*.01, affine+crease*.01+error, use),
               partly_flat=(predicted, half, use),
               one_plane=(predicted, observed, face == 2))
    reasons = {}
    for name, (hypothesis, current, valid) in bad.items():
        try:
            fold_evidence(x, y, face, hypothesis, current, valid)
        except measure.NUMERIC as exc:
            reasons[name] = str(exc)
        else:
            raise AssertionError(name)
    print("paired fold gain px", round(positive, 5), "rejections", reasons)


def compare_prepared(probe, search, data):
    """Recompute the old Jacobian at actual measured optical targets.

    This deliberately calls pg.strokes and pg.native *after* reading the
    current image. The cached implementation runs them before those reads.
    """
    pose, view, edge, surf, cached = probe.prepare(search.corners, data[2].shape)
    points, jac, da = pose.differential()
    _, duv = pg.optical(probe.camera, points, jac)
    line, _, _ = edge.measure(data[:2])
    shift = line.reshape(2, -1)-edge.predicted
    measured = replace(edge.segments, target=edge.segments.target+shift[..., None]*edge.normal)
    le, lj = pg.strokes(measured, view, duv)
    depth, weight, count = surf.measure(*data[2:])
    counts = np.zeros(3, int)
    counts[surf.supported] = count
    observed = data[2][surf.y, surf.x]/64.-surf.cx_delta
    surface = bundle.Interior(surf.indices, np.column_stack([surf.rays, surf.ids]),
                              observed, weight, tuple(counts))
    de, dj = pg.native(pose, surface, points, jac, da)
    baseline = np.vstack([lj.reshape(-1, 9), dj])
    baseline[:, 3:6] *= probe.engine.model.angle
    diff = [float(np.max(abs(cached-baseline))), float(np.max(abs(le.ravel()-line))),
            float(np.max(abs(de-depth)))]
    require(max(diff) < 1.e-8, ("jacobian or residual changed", diff))
    addr = (surf.y*data[2].shape[1]+surf.x)[weight > 0]
    require(len(np.unique(addr)) == len(addr), "a single disparity address voted twice")
    return diff, len(addr)


def settled():
    """A parked address plan must still respond to the current raw Q6."""
    src = Inputs(42)
    target = Scene(yaw=35.).render(17., 5.)
    with ExitStack() as stack:
        driver, (ctrl,) = arm(src, stack, False)
        for k in range(11, 17):
            args = driver.emit(src.emit(target), k)
            result = ctrl.update(*args)
            if k == 11:
                require(check_pose(result, args), "expected provisional pose")
            if k >= 14:
                verify(result, args, ("live",))
        follow = ctrl.live
        require(follow.parked is not None, "not parked")
        prior = result["box"]["rig_range_mm"]
        first_plan = follow.measure.layout
        delta, used = compare_prepared(follow.measure, follow.parked, args[-1])
        blob = read(src.emit(target)).copy()
        ok = blob["disp_q"] < 6144
        blob["disp_q"][ok] += 7
        args = driver.emit(blob.tobytes(), 17)
        result = ctrl.update(*args)
        verify(result, args, ("live",))
        require(result["box"]["evidence"]["track_route"] == "stationary_reprojection" and
                follow.measure.layout is first_plan, "not testing the cached path")
        change = result["box"]["rig_range_mm"]-prior
        require(change < -.25, "parked geometry ignored new raw observations")
        args = driver.emit(src.emit(target, "no_depth"), 18)
        result = ctrl.update(*args)
        require("box" not in result and "pose" not in result, "retained depth")
        print("prepared vs full peak errors", delta, "distinct native samples", used,
              "range change mm for +7 Q6 codes", round(change, 3))


def qualification(filename):
    """Characterise key availability on a signed historical developer roll.

    Rebuild only the reference geometry, with the sealed proposals unchanged.
    No session is created and no observation here can count as a live vote.
    """
    import re
    from collections import Counter
    from hashlib import sha256
    from dev_roll import read, save, path
    from auto_roll import sources
    from test_registration import fixture
    from test_track_motion import wire_types
    from geometry_v11.v19.track_rigid import Register
    from geometry_v11.v19.track_remeasure import Measure
    require(bool(re.fullmatch(r"auto_roll_\d{8}_\d{6}_\d{6}\.json", filename)), "wrong input")
    pack = read(filename)
    require(pack["type"] == "v19_auto_development" and pack["mode"] == "refine" and
            pack["temporal_guard"] is True and pack["compact"] is False and
            pack["development_only"] is True and pack["board"] is False and
            pack["blind"] is False and len(pack["rows"]) == 27, "not a verified developer roll")
    source = sources(pack["mode"])
    # The upstream nomination is a frozen input here. These are the kernels
    # used to recreate the optical chart and Q6 probes, not the current UI.
    for module in ("joint/current", "joint/lines", "measure", "optics/native",
                   "v19/lock", "v19/tracked_fit"):
        f = "software/host_pc/geometry_v11/"+module+".py"
        require(f in source and source[f] == pack["source"][f], "incompatible key geometry")
    count = Counter()
    reasons = Counter()
    wire = Counter()
    for last, raw, engine, lock in fixture(pack):
        count["groups"] += 1
        if lock is None:
            count["no_sealed_model"] += 1
            continue
        count["sealed_model"] += 1
        phase = "frame_8"
        try:
            # The same fixed order for all groups. No best-frame selection.
            key = lock.update(last[:2], *last[2:])
            count["last_reused_pass"] += 1
            phase = "key"
            registration = Register(last[:2], engine, key)
            challenge = Measure(lock)
            count["key_feasible"] += 1
            phase = "optical"
            first = measure.planes(raw[0])
            proposal = registration.propose(first[:2], np.asarray(key["corners"]))
            count["optical_reused"] += 1
            phase = "native"
            candidate = challenge.check(proposal, first[:2], *first[2:])
        except measure.NUMERIC as exc:
            reasons[phase+"_"+str(exc)[:72]] += 1
            continue
        fields = wire_types(candidate["evidence"])
        wire["measured_length_"+str(fields["length"])] += 1
        count["probe_reused"] += 1
    require(count["groups"] == 27 and count["probe_reused"]+sum(reasons.values()) ==
            count["sealed_model"], "incomplete qualification")
    require(source == sources(pack["mode"]), "source changed during qualification")
    print("historical input, REUSE ONLY", dict(count), dict(reasons), dict(wire))
    save("track_qualification", dict(type="key_eligibility", input=filename,
         input_sha256=sha256(path(filename).read_bytes()).hexdigest(),
         development_only=True, board=False, blind=False, live=False, new_exposures=0,
         measurements_verified=False, source=source, counts=count, reasons=reasons, wire=wire))


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--fold-only", action="store_true")
    parser.add_argument("--dev-qualification", metavar="SEALED_ROLL")
    options = parser.parse_args()
    if options.dev_qualification:
        qualification(options.dev_qualification)
    else:
        planar_alternative()
        if not options.fold_only:
            settled()
