"""Independent equivalence test against the unmodified V11 exclusion policy."""
from collections import Counter
import time

from dev_roll import np, cv2, require, summary, save
from test_auto_v19 import Receiver, Scene, sample, grid, session, verify
from udp_contest_v9 import DTYPE
from geometry_v11.quality import scoped_motion as old
from geometry_v11.v19 import tracked_motion as new
from geometry_v11.v19 import tracked_kernel


def outcome(function, *args):
    try:
        return function(*args)
    except ValueError as exc:
        return str(exc)


def hull(x, y, w=100, h=120):
    xy = np.asarray([[x, y], [x+w, y], [x+w, y+h], [x, y+h]]*2)
    return dict(left=xy, right=xy-[21., .5])


def addresses(rays):
    rng = np.random.default_rng(2026)
    remap = new.Address(rays)
    for i in range(8):
        mask = (rng.random(new.SHAPE) < 10.**(-i/2.)).astype("u1")
        mask[::479, ::639] = 1
        for eye in (0, 1):
            require(np.array_equal(remap.project(mask, eye), rays.project(mask, eye)), "tap mismatch")


def equivalence(rays):
    rng = np.random.default_rng(711)
    reference = np.zeros(new.SHAPE, DTYPE)
    for name in new.NAMES:
        reference[name] = rng.integers(16, 224, new.SHAPE, dtype="u1")
    fixed = old.Zones(2., 1., np.zeros(new.SHAPE, bool))
    base = hull(225., 160.)
    guard = new.Guard(reference, rays, base, fixed)
    portable = new.Guard(reference, rays, base, fixed, packed=False)
    outcomes = Counter()
    hot_count = intersections = 0
    for i in range(19):
        trial = reference.copy()
        for eye, name in enumerate(new.NAMES):
            # Deliberately probe the equality boundaries, wide correlated
            # motion, one-eye changes, moving background and mixed signs.
            delta = rng.integers(-2, 3, new.SHAPE, dtype="i2") if i > 3 else 0
            offset = [0, 4, -4, 5, -6][i] if i < 5 else 0
            trial[name] = reference[name].astype("i2")+delta+offset
            if i >= 5 and (eye == i % 2 or i % 3 == 0):
                w = 210 if i == 6 else 32
                h = 226 if i == 6 else 27
                x = int(rng.integers(0, new.SHAPE[1]-w))
                y = int(rng.integers(0, new.SHAPE[0]-h))
                trial[name][y:y+h, x:x+w] = 247
            if i in (1, 2):
                trial[name][100:120, 20:50] = reference[name][100:120, 20:50]+(offset+9)
            _, kept, hot = old.footprint(reference[name], trial[name])
            fresh = outcome(new.hot_samples, reference[name], trial[name])
            if kept > 1.:
                require(isinstance(fresh, str) and fresh == "global_lighting_change", "illumination")
            else:
                require(np.array_equal(fresh, hot), "6x6 threshold mismatch")
            hot_count += 1
        expected = outcome(old.exclusions, [reference, trial], rays)
        actual = outcome(guard.changes, trial)
        backup = outcome(portable.changes, trial)
        require(np.array_equal(actual, backup), "native vs portable")
        if isinstance(expected, old.Zones):
            require(np.array_equal(expected.excluded, actual), "protected coordinates changed")
            outcomes["localized"] += 1
            halo = new.expanded(actual)
            for k in range(15):
                xy = rng.random((8, 2))*[639., 479.]
                if k % 2:
                    xy = xy*.10+[k*32, k*26]
                candidate = dict(left=xy, right=xy[::-1])
                before = outcome(expected.disjoint, candidate)
                after = outcome(new.disjoint, halo, new.regions(candidate))
                require(before == after, "changed hull decision")
                intersections += 1
        else:
            require(isinstance(actual, (str, type(None))) and actual == expected, "changed motion veto")
            outcomes[expected or "clear"] += 1
    return dict(decisions=dict(outcomes), hot_masks=hot_count, intersections=intersections)


def profile():
    """Compare complete old and new tests. No timing threshold on a shared host."""
    rays = old.Rays(grid(-5, 23))
    scene = Scene()
    render = scene.render()
    inputs = [np.frombuffer(sample(render, i), DTYPE).reshape(new.SHAPE).copy() for i in (1, 2)]
    inputs[0]["raw_left"][42:68, 540:560] = 115
    inputs[0]["raw_right"][40:66, 520:540] = 127
    seed, pose = hull(230, 170), hull(231, 170)
    zones = old.exclusions(inputs, rays)
    guard = new.Guard(inputs[0], rays, seed, zones)
    portable = new.Guard(inputs[0], rays, seed, zones, packed=False)
    old_times, new_times, portable_times = [], [], []
    for i in range(32):
        start = time.perf_counter()
        latest = old.exclusions(inputs, rays)
        latest.disjoint(seed)
        zones.disjoint(pose)
        latest.disjoint(pose)
        middle = time.perf_counter()
        guard.after(pose, guard.before(inputs[1]))
        end = time.perf_counter()
        portable.after(pose, portable.before(inputs[1]))
        done = time.perf_counter()
        old_times.append(1000.*(middle-start))
        new_times.append(1000.*(end-middle))
        portable_times.append(1000.*(done-end))
    return dict(iterations=len(old_times), original_ms=summary(old_times),
                selected_ms=summary(new_times), portable_ms=summary(portable_times),
                packed=guard.packed is not None)


def kernel_equivalence():
    """Compare every pre-threshold float and every simple mask bit."""
    if tracked_kernel.library() is None:
        return 0
    rng = np.random.default_rng(92025)
    ref = np.zeros(new.SHAPE, DTYPE)
    for name in new.NAMES:
        ref[name] = rng.integers(0, 256, new.SHAPE, dtype="u1")
    kernel = tracked_kernel.Threshold(ref)
    total = 0
    for level in (1, 3, 7, 16, 31, 63, 127, 255, 511, 1023):
        for offset in (-2, 0, 2):
            trial = ref.copy()
            for name in new.NAMES:
                delta = rng.integers(-level, level+1, new.SHAPE, dtype="i2")
                trial[name] = np.clip(ref[name]+delta+offset, 0, 255)
            bits, masks = kernel.samples(trial)
            for i, name in enumerate(new.NAMES):
                delta = ref[name].astype("i2")-trial[name]
                expected = cv2.boxFilter(delta, cv2.CV_32F, (6, 6))[3:-2:2, 3:-2:2]
                require(np.array_equal(expected, kernel.work[i]), "normalized float mismatch")
                hot = new.hot_samples(ref[name], trial[name])
                require(np.array_equal(hot, masks[i, 3:-2:2, 3:-2:2]) and
                        hot.sum() == masks[i].sum() and
                        bool(hot.any()) == bool(bits & (1 << i)), "packed threshold mismatch")
                total += 1
    return total


def background():
    """An independently changing patch can be excluded only away from the parcel."""
    scene = Scene()
    render = scene.render()
    receiver = Receiver(scene.cam, 42)
    auto = session.Automatic(receiver.geom, grid(), refinement="refine")
    try:
        for k in range(29):
            raw = np.frombuffer(sample(render, k), DTYPE).reshape(new.SHAPE).copy()
            # Identical raw and rectified taps for an identity grid.
            for key in ("raw_right", "right", "raw_left", "left"):
                raw[key][24:47, 530:555] = 181 if k % 2 else 65
                if k == 28:
                    raw[key][201:214, 266:292] = 5
            args = receiver.emit(raw.tobytes(), k)
            result = auto.update(*args)
            if k == 7:
                solved = auto.job.result(timeout=8.)
                require(solved[0] is not None and solved[0].guard is not None,
                        ("no stationary exclusion", solved[1]))
            if k >= 9:
                verify(result, args, ("live",) if k < 28 else ("lost",))
        require(result.get("reason") == "motion_at_object", "guard did not veto touching motion")
        return auto.report()
    finally:
        auto.close()


def run():
    cv2.setNumThreads(1)
    from auto_roll import sources
    identity = sources("refine", archive=False)
    trials = []
    for calibration in (grid(), grid(-7, 113), grid(111, -339)):
        rays = old.Rays(calibration)
        addresses(rays)
        trials.append(equivalence(rays))
    packed_planes = kernel_equivalence()
    timing = profile()
    tracking = background()
    print("exact", trials)
    print("synthetic motion checks", timing, "packed planes", packed_planes)
    print("fresh exposures", tracking["states"], "challenge ms", tracking["stages_ms"]["challenge"])
    require(identity == sources("refine", archive=False), "mixed revisions")
    save("auto_scope", dict(type="motion_mask_equivalence", address_cases=48,
                           source=identity, equivalence=trials, timing=timing, active=tracking,
                           packed_planes=packed_planes,
                           synthetic=True, board=False, blind=False, hardware_fps=None))


if __name__ == "__main__":
    run()
