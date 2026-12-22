"""Check initialization and fresh frames on the matching-core rig.

No saved live images, calibration labels, analytical surfaces or truth
dimensions are accepted by predict(). Truth is used after sealing results.
"""
import argparse
from pathlib import Path
from collections import Counter
import re
import time
from dev_pixels import np,cv2,stamp,get,store,sha,require,RESULTS
from metric_trial import CODE,trial_path
from metric_pairs import signature,pair_set
from bench_room import geometry,sequence,CAM
from geometry_v11 import measure,support_profile
from geometry_v11.studio import automatic
from geometry_v11.optics import native
from udp_contest_v9 import DTYPE,reliable


def locate(build,run):
    require(re.fullmatch(r"room_\d{8}_\d{6}_\d{6}",run),"room ID")
    directory = build/run
    require(directory.resolve()==directory and signature(build)==get(directory/"lock.json"),
            "build or generator mismatch")
    return directory


def pixels(directory,index,part,entry=None):
    name = f"case_{index:02d}_{part}"
    folder = directory/name
    report = get(folder/"result.json")
    if entry is not None:
        for field in report:
            require(report[field]==entry[field],"changed run")
    require(report["name"]==name and report["eyes"]==sha(folder/"eyes.bin") and
            report["codes"]==sha(folder/"codes.bin") and report["cycles"]==sha(folder/"cycles.log"),
            "input digest")
    a = np.fromfile(folder/"eyes.bin","u1").reshape(8,480,640,2)
    b = np.fromfile(folder/"codes.bin",CODE).reshape(a.shape[:-1])
    out = np.zeros(b.shape,DTYPE)
    out["raw_left"]=out["left"]=a[...,0]
    out["raw_right"]=out["right"]=a[...,1]
    out["disp_q"]=b["disp_q"]
    out["conf"]=b["conf"]
    for f in out:
        require(np.array_equal(support_profile.reference(f["disp_q"],f["conf"]),f["conf"]&1),
                "axial mismatch")
    out.flags.writeable = False
    return out


def brief(m):
    return {k:m[k] for k in ("dims","volume_cm3","rig_range_mm","xyz","method","reason") if k in m}


def refit(engine,test):
    if engine is None:
        return dict(reason="no_model")
    begin = time.perf_counter()
    try:
        found = engine.update((test["left"],test["right"]),test["disp_q"],test["conf"])
        return dict(ms=(time.perf_counter()-begin)*1000.,**brief(found))
    except measure.NUMERIC as e:
        return dict(reason=str(e)[:72])


def predict(first,future,cam,prime=None):
    try:
        if prime is None:
            engine,data = automatic.prime(first,cam,accelerated=True)
        else:
            engine,data = prime(first,cam)
    except measure.NUMERIC as exc:
        engine,data = None,dict(unassisted=dict(reason=str(exc)[:72]))
    result = {k:brief(data[k]) for k in ("unassisted","top","facets") if k in data}
    if future is not None:
        result["follow"] = [refit(engine,r) for r in future]
    return result


def rates(rows):
    return Counter(e["unassisted"].get("method",e["unassisted"].get("reason","unknown")) for e in rows)


def inputs(directory):
    index = get(directory/"index.json")
    require(index["inputs"]==get(directory/"lock.json") and
            index["synthetic"] and index["rtl"] and not index["physical"],"incorrect source")
    records = index["records"]
    require([(r["index"],r["part"]) for r in records]==list(pair_set()),"roster")
    return {(r["index"],r["part"]):r for r in records}


def compare(directory,k):
    """Characterize the unchanged codes only where the surface is known."""
    a = pixels(directory,k,0)
    eyes,disp,mask = sequence(k,0)
    require(np.array_equal(a["left"],eyes[...,0]) and np.array_equal(a["right"],eyes[...,1]),
            "regenerated eyes do not match")
    inner = cv2.erode(mask.astype("u1"),np.ones((17,17),"u1")).astype(bool)
    c,q = a["conf"],a["disp_q"]
    valid = reliable(q,c) & ((c&192)==192)
    out = {}
    for name,m in (("native",valid),("support",valid&((c&1)!=0))):
        picked = m&inner
        signed = (q.astype("f8")/64.-disp)[picked]
        ok = abs(signed)<1.
        out[name] = dict(pool=int(inner.sum())*len(q),n=len(signed),large=int((~ok).sum()),
                         mae_sum=float(abs(signed).sum()),
                         inlier_sum=float(abs(signed[ok]).sum()))
    return out


def score(m,truth):
    a = np.array(truth["dims"])
    b = np.array(m["dims"])
    return (100.*(np.r_[b/a,np.prod(b/a),m["rig_range_mm"]/truth["center_mm"]]-1.)).tolist()


def summarize(rows,output_dir):
    positives,negatives = rows[:16],rows[16:]
    ok = [j for j,r in enumerate(positives) if "dims" in r["unassisted"]]
    output = dict(solved=len(ok),abstained=16-len(ok),
                  false=sum("dims" in r["unassisted"] for r in negatives),fresh=0,
                  consecutive=0,verified_groups=0)
    matched,supported,latency = [],[],[]
    for k,row in enumerate(positives):
        truth = geometry(k)[-1]
        row["response"] = compare(output_dir,k)
        if k not in ok:
            continue
        a = row["error_pct"] = score(row["unassisted"],truth)
        matched.append(a)
        consecutive=0
        hit=0
        for v in row["follow"]:
            if "dims" not in v:
                consecutive=0
                continue
            output["fresh"]+=1
            latency.append(v["ms"])
            v["error_pct"] = score(v,truth)
            supported.append(v["error_pct"])
            consecutive+=1
            if consecutive>=2:
                hit+=1
                output["consecutive"]+=1
        output["verified_groups"]+=int(hit>0)
    if matched:
        output["median_initial"] = np.median(abs(np.array(matched)),axis=0).tolist()
    if supported:
        output["median_follow"] = np.median(abs(np.array(supported)),axis=0).tolist()
        output["ms_tails"] = np.percentile(latency,[50,95]).tolist()
    return output


def run(build,run,prime=None,extra=(),title="auto"):
    from studio_endurance import versions
    cv2.setNumThreads(1)
    require(native.connect(),"build optics")
    directory = locate(build,run)
    def seal():
        return dict(experiment=sha(directory/"index.json"), programs=versions(),
                    runner=sha(Path(__file__)),extra={p.name:sha(p) for p in extra})
    lock=seal()
    roster = inputs(directory)
    found=[]
    for k in range(20):
        f = pixels(directory,k,0,roster[k,0])
        later = pixels(directory,k,1,roster[k,1]) if (k,1) in roster else None
        item = predict(f,later,dict(CAM),prime)
        found.append(item)
        print(k,item["unassisted"].get("method",item["unassisted"].get("reason")),
              sum("dims" in f for f in item.get("follow",())),flush=True)
    require(seal()==lock and locate(build,run)==directory,"source changed")
    out = RESULTS/("rig_prediction_"+title+"_"+stamp()+".json")
    digest = store(out,dict(source=lock,rows=found,synthetic=True,board=False,rtl=True))
    print(out.name,digest,flush=True)
    require(sha(out)==digest,"storage failure")
    rows = get(out)["rows"]
    scored = summarize(rows,directory)
    require(seal()==lock,"changed during score")
    result = RESULTS/("rig_score_"+title+"_"+stamp()+".json")
    print(result.name,store(result,dict(stats=scored,rows=rows,prediction=digest,live=False,synthetic=True)))
    print(scored)
    require(scored["false"]==0,"negative control violation")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("build")
    p.add_argument("run_id")
    args=p.parse_args()
    run(trial_path(args.build),args.run_id)
