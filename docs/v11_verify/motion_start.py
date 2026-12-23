"""Independent static starts before and after an artificial move, with/without empty floor.

Synthetic E95 only. Operator actions supplied by the protocol: capture the
empty floor, then two eight-frame still bursts. No target sizes or distances
are inputs. All misses are retained. Each solver sees the exact same frames.
"""
from pathlib import Path
from motion_course import course, OUT, short
from dev_pixels import require, cv2, get, sha, store, stamp, np
from geometry_v11 import field_solve, measure
from geometry_v11.studio import inspection, automatic
from geometry_v11.optics import bootstrap, native
from geometry_v11.joint import uprights
from geometry_v11.quality import static_review, solid_evidence


def census(raw, cam):
    try:
        start = bootstrap.initialize(raw, cam)
    except measure.NUMERIC as exc:
        return dict(start=str(exc)[:80])
    chart, ev = start.chart, start.evidence
    q, mask = ev.observed
    counts = dict(stable=int(mask.sum()))
    for key in ("floor", "top", "facets", "unassisted"):
        counts[key] = start.result[key].get("reason", "ok")
    try:
        cols = uprights.accumulate(chart, q, mask)
        counts["columns"] = len(cols.x)
        modes = cols.modes()
        counts["modes"] = len(modes)
        counts["proposals"] = len(list(bootstrap.facets.hypotheses(chart, ev.eyes, cols)))
    except measure.NUMERIC as exc:
        counts["columns_stop"] = str(exc)[:80]
    return counts


def infer(raw, cam, ref):
    model, status = inspection.reconstruct(raw, cam, ref)
    kept = {k:status[k] for k in ("accelerated", "floor", "top", "walls", "facets", "combined",
                                "elapsed_ms", "visibility", "used_reference") if k in status}
    if model is None:
        return dict(reason=status["combined"], status=kept)
    require(status["visibility"] == "checked" and model["accuracy_verified"] is False, "untested")
    return dict(short(model), method=model["method"], status=kept)


def run():
    cv2.setNumThreads(1)
    require(native.connect(), "same native solver required")
    scripts = [Path(__file__), Path(__file__).with_name("motion_course.py")] + [
        Path(m.__file__) for m in (bootstrap, inspection, automatic, uprights, static_review, solid_evidence, field_solve)]
    sources = {p.name:sha(p) for p in scripts}
    rows = []
    for i, (receipt, frames, cam) in enumerate(course()):
        trials = []
        try:
            refs = [field_solve.Background(frames[:8], cam)]
        except measure.NUMERIC as exc:
            ref_error = dict(reason='reference_'+str(exc)[:60])
            refs = []
        for j in (8, 32):
            raw = frames[j:j+8]
            counts = census(raw, cam)
            single = infer(raw, cam, ())
            prior = infer(raw, cam, refs) if refs else ref_error
            trials.append(dict(end=j+7, discovery=counts, single=single, prior=prior))
            print(i, j, counts.get("columns"), counts.get("modes"), counts.get("proposals"),
                  counts.get("top"), counts.get("facets"), single.get("reason", "ok"),
                  prior.get("reason", "ok"), flush=True)
        rows.append(dict(receipt=receipt, cam=cam, trials=trials))
    path = OUT / ("start_course_"+stamp()+".json")
    require(path.resolve()==path and not path.exists() and len(rows)==28, "out")
    require(sources=={p.name:sha(p) for p in scripts}, "changed solvers")
    store(path, dict(inputs=sources, epoch=95, synthetic=True, development_only=True, rows=rows))
    print(path.name, sha(path))


if __name__ == "__main__":
    run()
