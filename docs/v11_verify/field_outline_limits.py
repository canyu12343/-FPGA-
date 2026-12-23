"""Find which reference and silhouette assumptions fail on observed E97 bursts.

No scoring, no target dimensions, no cross-split search. Use the archived
unassisted solver only after the scene pairing decision as a diagnostic.
"""
from pathlib import Path
from collections import Counter
from dev_pixels import require, sha, stamp, store, cv2, np
from field_predict import data_hash
from studio_archive import EARLY, SESSION, session, bursts
from motion_outline import inputs, OUT, native, field_solve, measure
from geometry_v11 import burst
from geometry_v11.joint import outline_floor as of
from geometry_v11.optics import support
from geometry_v11.field_lab import background
import review_history


def inspect(frames,cam,refs):
    ev = native.Evidence(frames)
    value = burst.check([(f["raw_left"].copy(), f["raw_right"].copy()) for f in frames])
    chart, info = support.fit(ev, cam, value)
    feats = tuple(background.field_reference.features(im) for im in ev.eyes)
    tests = []
    for ref in refs:
        delta = [abs(ref.old["height_mm"]-chart.h), abs(ref.old["down_deg"]-info["down_deg"])]
        try:
            detail = background.align(ref, ev.eyes, feats, chart, info)
            tests.append(dict(delta=delta, verdict="good", proof=detail.proof))
        except measure.NUMERIC as ex:
            tests.append(dict(delta=delta, verdict=str(ex)[:64]))
    out = dict(tests=tests)
    try:
        scene = background.best_reference(refs, ev.eyes, chart, info)
        pair, rays, measured = of.select(chart, ev, scene, info["sigma_px"])
        solver = of.Fit(chart, pair, rays, measured)
        p = solver.initial()[0].x
        hull = solver.silhouette(solver.shape(p)[0])
        out["noise"] = [light[-1] for light in scene.lights]
        out["hull_error"] = np.percentile(abs((hull@of.DIRECTIONS).max(1)-solver.goal),[50,90,100]).tolist()
        out["motion"] = scene.proof["max_shift_px"]
        out["q6_error"] = float(np.median(abs(solver.residual(*solver.shape(p)[:2]))))
        out["arc_hits"] = []
        for eye, poly in enumerate(hull):
            idx = cv2.convexHull(poly.astype("f"),returnPoints=False).ravel()
            out["arc_hits"].append([len(of.crossings(ev.eyes[eye],scene.lights[eye],poly[a],poly[b]))
                                     for a,b in zip(idx,np.roll(idx,-1),strict=True)])
        out["extent"] = [a.extent.tolist() for a in pair]
    except measure.NUMERIC as ex:
        out["failure"] = str(ex)[:68]
    return out


def run():
    cv2.setNumThreads(1)
    require(native.connect(),"native")
    src = inputs()
    rows = {}
    for name in (EARLY, SESSION):
        refs = [field_solve.Background(raw,cam) for _,raw,cam in bursts(session(name), "empty_ref")]
        for key, frames, cam in bursts(session(name),"dev_tune"):
            result = inspect(frames,cam,refs)
            rows[key[:7]] = dict(result,digest=data_hash(frames))
    require(inputs()==src and len(rows)==21,"observations")
    # Only the existing estimated footprint is needed for a disagreement check.
    _, saved = review_history.records()
    failures = Counter()
    for tag, row in rows.items():
        item, _ = saved[tag]
        require(item["sensor_sha256"]==row["digest"],"unrelated estimate")
        outcomes = [x["verdict"] for x in row["tests"]]
        if "good" not in outcomes:
            reason = tuple(sorted(set(s for s in outcomes if s!="other_view"))) or ("other_view",)
            failures[",".join(reason)] += 1
        if "extent" in row and "dims" in item["review"]:
            uv = np.array(item["review"]["left"])
            delta = np.array(row["extent"][0])-np.r_[uv.min(0),uv.max(0)]
            row["screen_delta"] = delta.round(2).tolist()
        print(len(outcomes),outcomes,row.get("failure", "paired"),
              row.get("screen_delta","-"),row.get("arc_hits","-"),flush=True)
    path = OUT/("outline_issues_"+stamp()+".json")
    require(path.resolve()==path and not path.exists(),"destination")
    store(path,dict(sources=src, driver=sha(Path(__file__)), development_only=True, rows=rows))
    print(failures,path.name,sha(path))


if __name__=="__main__":
    run()
