"""Thin solids and depth-only changes, without a device or a visual label."""
from collections import Counter
from time import perf_counter

from dev_roll import save, summary
from test_auto_v19_compact import (DTYPE, Scene, acquire, burst, cv2, measure, np,
                                   require)


def change(frames, foreground, fault):
    """Independent control using the exact same grayscale in both eyes.

    One test changes only the native Q6 of the second half. The other
    reverses the sign across the image, defeating a global mean test.
    Neither control changes validity, image photometry or projected shape.
    """
    output = list(frames[:4])
    yy, xx = np.mgrid[:480, :640]
    if fault == "uniform":
        step = 16
    elif fault == "ramp":
        step = np.clip(np.rint((xx-320)*.60), -24, 24).astype("i")
    else:
        raise ValueError("unexpected injection")
    for source in frames[4:]:
        raw = source.copy()
        valid = foreground & (raw["disp_q"] < 6144)
        shifted = np.clip(raw["disp_q"].astype("i")+step, 1, 6143)
        raw["disp_q"][valid] = shifted[valid]
        output.append(np.frombuffer(raw.tobytes(), DTYPE).reshape(yy.shape))
    return tuple(output)


def replay(scene, frames, guard):
    trace = {}
    start = perf_counter()
    try:
        seed = acquire.cold(frames, scene.cam, uprights=True, temporal_guard=guard, trace=trace)
        anchor = acquire.reviewed(seed, frames, "refine")
        result = dict(found=True, source=trace["source"], dims=anchor.proposal["dims"])
    except measure.NUMERIC as exc:
        result = dict(found=False, reason=str(exc))
    return dict(result, ms=1000.*(perf_counter()-start),
                gate_ms=trace.get("half_check_ms", 0.)+trace.get("review_half_check_ms", 0.),
                faces=len(trace.get("half_check", ())))


def run():
    from auto_roll import sources
    cv2.setNumThreads(1)
    source = sources("refine", archive=False)
    rows = []
    counts = Counter()
    scenes = ((1070., 148., 294., 47., 37.), (1290., 174., 328., 56., -41.),
              (1650., 180., 326., 58., 39.), (2160., 178., 292., 56., -34.),
              (2850., 175., 301., 49., 32.), (3000., 156., 308., 46., 0.))
    for i, spec in enumerate(scenes):
        scene = Scene(*spec)
        fixed = burst(scene, "", 8740+i*60)
        foreground = scene.render()[2] > 0.
        cases = dict(clean=fixed, poster=burst(scene, "poster", 8760+i*60),
                     uniform=change(fixed, foreground, "uniform"),
                     ramp=change(fixed, foreground, "ramp"))
        for name, data in cases.items():
            original = replay(scene, data, False)
            guarded = replay(scene, data, True)
            print(i, name, original.get("reason", "model"), guarded.get("reason", "model"))
            if name == "clean":
                counts["observed_controls"] += int(guarded["found"])
                counts["controls_changed"] += int(original["found"] != guarded["found"] or
                    original.get("dims") != guarded.get("dims"))
            else:
                counts["negatives"] += 1
                counts["before_false"] += int(original["found"])
                counts["after_false"] += int(guarded["found"])
            rows.append(dict(index=i, injection=name, original=original, guarded=guarded))
    times = [r["guarded"]["gate_ms"] for r in rows if r["guarded"]["gate_ms"] > 0.]
    require(source == sources("refine", archive=False), "mixed sources")
    print("thin controls", dict(counts))
    save("auto_thin", dict(type="analytic_thin_safety", source=source, rows=rows,
         counts=dict(counts), gate_ms=summary(times) if times else [], blind=False,
         synthetic=True, board=False, accuracy_verified=False, hardware_fps=None))
    require(counts["after_false"] == 0 and counts["negatives"] == 18, "false thin box")
    require(counts["controls_changed"] == 0 and counts["observed_controls"] > 0,
            "clean thin control changed or missing")


if __name__ == "__main__":
    run()
