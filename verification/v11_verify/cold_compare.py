"""Paired cold starts, same-frame revalidation and invalid cross-scene updates.

Input is limited to the two checked development sessions. No size, pose, range
or reference scene is passed to a solver. Each recorded exposure overlaps
the start that uses it. It is not an independent test of temporal generalization.
"""
from collections import Counter
import time
from dev_pixels import ROOT, RESULTS, Path, store, require, stamp, np, cv2, sha
import joint_predict as source
from geometry_v11 import field_corner, field_rim, measure as m
from geometry_v11.studio import automatic
from geometry_v11.studio.stream import quantiles
from geometry_v11.optics import native


def versions(guarded):
    pkg = ROOT/"software/host_pc/geometry_v11"
    paths = [Path(__file__), Path(automatic.__file__), pkg/"joint/current.py",
             native.SOURCE, native.SO, native.TAG]
    paths += [pkg/"optics"/(name+".py") for name in
              ("__init__","bootstrap","support","native","projective","anchor","rim")]
    if guarded:
        paths.extend([pkg/"quality/visibility.py",pkg/"quality/solid_evidence.py"])
    return dict(source=source.versions(),guarded=guarded,
                fast={v.relative_to(ROOT).as_posix():sha(v) for v in paths})


def cold(frames, cam, fast, start_engine):
    start = time.perf_counter()
    engine, record = start_engine(frames, cam, accelerated=fast)
    ms = (time.perf_counter()-start)*1000.
    box = record["unassisted"]
    state = []
    values = []
    times = []
    if engine:
        for frame in frames:
            l,r,q,c = m.planes(frame)
            start = time.perf_counter()
            try:
                fresh = engine.update((l,r), q, c)
            except m.NUMERIC as exc:
                state.append(str(exc))
            else:
                times.append((time.perf_counter()-start)*1000.)
                require(fresh["fresh"] and not fresh["accuracy_verified"],"state flag")
                state.append("ok")
                values.append([*fresh["dims"],fresh["range_mm"]])
    return engine, dict(ms=ms, decision=box.get("method",box.get("reason")),
                        state=state, values=values, frame_ms=times), box


def controls(engines, pool, empty):
    cases, false = Counter(), Counter()

    def challenge(label, engine, eyes, q, conf):
        cases[label] += 1
        try:
            engine.update(eyes,q,conf)
        except m.NUMERIC:
            return
        false[label] += 1

    for key, engine in engines.items():
        l,r,q,c = pool[key]
        challenge("right_missing",engine,(l,np.zeros_like(r)),q,c)
        challenge("left_missing",engine,(np.zeros_like(l),r),q,c)
        challenge("invalid_range",engine,(l,r),np.full_like(q,65535),c)
        challenge("no_confidence",engine,(l,r),q,np.zeros_like(c))
        challenge("offset_range",engine,(l,r),(q+96).astype("u2"),c)
        for other,(l2,r2,q2,c2) in pool.items():
            if key == other:
                continue
            challenge("empty" if other in empty else "next_scene",engine,(l2,r2),q2,c2)
            challenge("other_right",engine,(l,r2),q,c)
            challenge("other_range",engine,(l,r),q2,c2)
    return dict(cases=dict(cases), false=dict(false))


def run(guarded=False):
    start_engine = automatic.guarded if guarded else automatic.prime
    cv2.setNumThreads(1)
    require(native.connect(), "run build_optics.py first")
    version = versions(guarded)
    empty = {key for name in (source.EARLY,source.SESSION)
             for key,_,_ in source.bursts(source.session(name),"empty_ref")}
    require(len(empty)==6, "empty bank")
    rows, pool, engines = {}, {}, {}
    for i,(key,frames,cam,_) in enumerate(source.roster()):
        digest = source.previous.first.data_hash(frames)
        require(key not in rows and len(frames)==8 and all(not f.flags.writeable for f in frames),
                "input verification")
        first = bool(i%2)
        result = {flag:cold(frames,cam,flag,start_engine) for flag in (first,not first)}
        _, ref, a = result[False]
        engine, new, b = result[True]
        require((ref["decision"], ref["state"]) == (new["decision"], new["state"]),
                "model or current-frame decision changed")
        delta = 0.
        if engine is not None:
            require(key not in empty and "dims" in a and "dims" in b,"empty detection")
            delta = float(np.max(abs(np.asarray(a["corners"])-b["corners"])))
            if new["values"]:
                delta = max(delta,float(np.max(abs(np.asarray(ref["values"])-new["values"]))))
            engines[key] = engine
        require(delta < .01, "more than 10 micrometres numerical change")
        evidence = native.Evidence(frames)
        reference = field_corner.observed(frames)
        require(all(np.array_equal(x,y) for x,y in zip(
                    (*evidence.eyes,*evidence.observed),(*field_rim.data8(frames)[:2],*reference),strict=True))
                and source.previous.first.data_hash(frames)==digest, "different pixels")
        pool[key] = m.planes(frames[-1])
        rows[key] = dict(sensor_sha256=digest, empty=key in empty, fast_first=first, delta_mm=delta,
                         reference=ref, fast=new)
        print(i+1, ref["decision"], round(ref["ms"]), round(new["ms"]), round(delta,6), flush=True)
    require(len(rows)==27 and len(engines)==19 and len(set(rows)&empty)==6, "roster")
    summary = {}
    for branch in ("reference","fast"):
        positives = [row[branch] for row in rows.values() if not row["empty"]]
        times = [t for row in positives for t in row["frame_ms"]]
        summary[branch] = dict(cold_ms=quantiles([row["ms"] for row in positives]),
                               empty_ms=quantiles([rows[k][branch]["ms"] for k in empty]),
                               eligible=len(engines), scenes=len(positives),
                               frame_ms=quantiles(times), fresh=len(times), total=8*len(positives))
    tests = controls(engines,pool,empty)
    require(version==versions(guarded),"code changed")
    out = RESULTS/("optics_compare_"+stamp()+".json")
    print(out.name,store(out,dict(source=version,rows=rows,summary=summary,negative=tests,
                                 epoch=97,overlap_with_seed=True,development_only=True,
                                 blind_opened=False,images_saved=False,live=False)))
    for branch,data in summary.items():
        print(branch,data["cold_ms"],data["fresh"],data["frame_ms"]["median"])
    print("max unit delta mm",max(row["delta_mm"] for row in rows.values()),tests)
    require(not tests["false"] and sum(tests["cases"].values())==1577 and
            summary["fast"]["fresh"]==142,"negative or positive regression")


if __name__=="__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--guarded",action="store_true")
    run(parser.parse_args().guarded)
