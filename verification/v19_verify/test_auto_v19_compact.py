"""Independent analytic controls for the compact folded-surface detector.

Only fictitious calibrated pixels are passed to the acquisition controller.
Printed/occluded views are deliberately hostile counterexamples. No board
or archived imagery is read. No handoff loop here is a throughput test.
"""
from collections import Counter
from dev_roll import save
from test_auto_v19 import (DTYPE, Receiver, Scene, acquire, cv2, grid, measure,
                           np, require, sample, session, verify)


def fixture(scene, offset=0., fault=""):
    """Produce floor and object channels in calibrated rectified coordinates."""
    left, right, obj = scene.render(offset)
    cam, n = scene.cam, scene.axes[0]/np.linalg.norm(scene.axes[0])
    yy, xx = np.mgrid[:480, :640].astype("f")
    ground = -(n[1]*(yy-cam["cy"])/cam["fy"]+n[2])
    fb = cam["fx"]*cam["baseline_mm"]
    floor = np.maximum(0., ground*fb/345.).astype("f")
    foreground = obj > 0.
    depth = np.where(foreground, obj, floor)
    if fault == "empty":
        depth = floor
    if fault in ("poster", "slanted"):
        # Keep *both* optical images of the real folded outline and give
        # the whole foreground a single consistent upright Q6 surface.
        tangent = np.array([0., n[2], -n[1]])
        normal = tangent+np.array([.32 if fault == "slanted" else 0., 0., 0.])
        projection = (normal[0]*(xx-cam["cx"])/cam["fx"]+
                      normal[1]*(yy-cam["cy"])/cam["fy"]+normal[2])
        sheet = fb*projection/np.dot(normal, scene.center)
        depth = np.where(foreground, sheet, floor)
    if fault == "no_q6":
        depth = np.where(foreground, 0., floor)
    images = []
    for eye, image in enumerate((left, right)):
        floor_image = 43.+4.*np.cos(.23*(xx+eye*floor))
        floor_image += 4.*np.sin(.13*yy+.22*(xx+eye*floor))
        if fault == "empty":
            images.append(floor_image)
        else:
            images.append(np.where(image > 54., image, floor_image).astype("f"))
    if fault == "occluder":
        # A fully supported nearer vertical strip seen by both cameras.
        # It crosses the entire object. Its apparent shift is its actual d.
        disp = 24
        for eye, image in enumerate(images):
            u = xx+eye*disp
            cover = (u >= 311) & (u < 331) & (yy > 125) & (yy < 355)
            image[cover] = (70.+28.*np.sin(.91*u[cover]+.34*yy[cover]))
            if not eye:
                depth[cover] = disp
    return *images, np.asarray(depth, dtype="f")


def burst(scene, fault, start):
    first = fixture(scene, fault="" if fault == "one_half" else fault)
    second = fixture(scene, fault="poster") if fault == "one_half" else first
    return tuple(np.frombuffer(sample(first if k < 4 else second, k+start),
                               DTYPE).reshape(480, 640) for k in range(8))


def decisions(scene, frames, mode="refine"):
    results = {}
    for variant in ("base", "guard", "compact"):
        trace = {}
        try:
            seed = acquire.cold(frames, scene.cam, trace=trace, compact=variant == "compact",
                                temporal_guard=variant == "guard", uprights=True)
            winner = acquire.reviewed(seed, frames, mode)
            report = dict(found=True, origin=trace["source"], review=trace.get("review"))
            if trace["source"] == "measured_compact":
                proof = trace["held"]
                require(len(proof["gains_px"]) == 4 and min(proof["gains_px"]) > 2./64.
                        and abs(proof["cosine"]) < .14, "unsupported corner")
                current = trace.get("review_held", proof)
                require(min(current["gains_px"]) > 2./64., "stale fold after refinement")
                report.update(held=proof, current=current)
            require(winner.proposal["accuracy_verified"] is False, "unscored accuracy")
        except measure.NUMERIC as exc:
            report = dict(found=False, reason=str(exc), detail=trace.get("compact_error", ""))
        results[variant] = report
    return results


def live(scene, mode="refine"):
    driver = Receiver(scene.cam, 42)
    ctrl = session.Automatic(driver.geom, grid(), refinement=mode, compact=True)
    try:
        fixed = fixture(scene)
        plan = [fixed]*14+[fixture(scene, k*.5) for k in range(1, 9)]
        plan.extend([plan[-1]]*6)
        plan.append(fixture(scene, fault="occluder"))
        plan.append(fixture(scene, fault="empty"))
        states = []
        for k, view in enumerate(plan):
            args = driver.emit(sample(view, 9090+k), k)
            result = ctrl.update(*args)
            if k == 7:
                ctrl.job.result(timeout=12.)
            if result["state"] == "live":
                proof = result["box"]["evidence"]
                require(proof["anchor_source"] == "measured_compact" and
                        proof["anchor_method"] == "facets" and
                        proof.get("temporal_faces", 0) >= 2, "incomplete live fold provenance")
                review = ctrl.live.proposal.get("review", {})
                actual = review.get("checks", {}).get("roof_evidence")
                require(proof.get("anchor_roof") == actual, "mismatched height evidence")
            if k in range(14, 22) or k >= 28:
                verify(result, args, ("waiting", "discovering", "checking", "lost"))
            else:
                verify(result, args, ("waiting", "discovering", "checking", "live", "lost"))
            states.append(result["state"])
        require("live" in states[:14] and "live" in states[22:28], "no independent live transfer")
        return dict(states=states, estimates=ctrl.report())
    finally:
        ctrl.close()


def run():
    from auto_roll import sources
    cv2.setNumThreads(1)
    identity = sources("refine", archive=False)
    records = []
    for j, config in enumerate(((2070., 212., 388., 167., 34.),
                                (2880., 205., 390., 176., 34.),
                                (2900., 164., 325., 123., -28.))):
        scene = Scene(*config)
        counts = Counter()
        for n, fault in enumerate(("", "poster", "slanted", "empty", "no_q6",
                                   "one_half", "occluder")):
            raw = burst(scene, fault, 9090+12*n)
            result = decisions(scene, raw)
            record = dict(index=j, injected=fault or "control", decisions=result)
            records.append(record)
            print(j, record["injected"], [r.get("origin") or r.get("detail") or r.get("reason")
                                          for r in result.values()])
            for key, row in result.items():
                if row["found"]:
                    counts[key] += 1
        print("all positive decisions", j, dict(counts))
    movement = live(scene)
    print("independent motion", movement["states"], movement["estimates"]["routes"])
    require(identity == sources("refine", archive=False), "source changed during controls")
    save("auto_held", dict(type="synthetic_holdout_controls", source=identity, records=records,
         motion=movement, blind=False, synthetic=True, board=False,
         accuracy_verified=False, hardware_fps=None))
    require(all(not item["decisions"]["compact"]["found"] for item in records
                if item["injected"] != "control"), "false synthetic fold")
    require(all(not item["decisions"]["guard"]["found"] for item in records
                if item["injected"] != "control"), "guard-only false synthetic fold")
    require(all(item["decisions"]["guard"]["found"] == item["decisions"]["base"]["found"]
                for item in records if item["injected"] == "control"), "guard-only lost control")
    require(all(item["decisions"]["compact"]["found"] for item in records
                if item["injected"] == "control"), "missing positive control")
    require(movement["estimates"]["routes"].get("source_measured_compact") == 1,
            "new route unexercised")


if __name__ == "__main__":
    run()
