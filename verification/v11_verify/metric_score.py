"""Score E98 on the same rendered paired inputs as bench_off_floor."""
from collections import Counter
import argparse
import re
from metric_trial import CODE, trial_path, dataset, verify
from bench_off_floor import make_scene, versions
from dev_pixels import RESULTS, Path, sha, get, store, stamp, cv2, np, require
from geometry_v11 import support_profile, measure
from geometry_v11.optics import evidence, native
from udp_contest_v9 import reliable


def replay(cache,entry):
    k = entry["kind"]
    name = f'{k}_{entry["index"]:03d}'
    path = cache/name
    require(entry["name"]==name and get(path/"row.json")==entry,"different row")
    for f,key in (("eyes.bin","eyes"),("codes.bin","output"),("run.log","log")):
        require(sha(path/f)==entry[key],"changed "+name)
    meta,raw,cam,truth = make_scene(entry["index"],k)
    eyes = np.fromfile(path/"eyes.bin","u1").reshape(8,480,640,2)
    require(np.array_equal(eyes[...,0],raw["left"]) and np.array_equal(eyes[...,1],raw["right"]),
            "render changed")
    codes = np.fromfile(path/"codes.bin",CODE).reshape(raw.shape)
    q,c = codes["disp_q"],codes["conf"]
    for frame,flag in zip(q,c):
        require(np.array_equal(support_profile.reference(frame,flag),flag&1),"E98 support mismatch")
    paired = {}
    if k=="independent":
        # Agreement with the noisy quantized render, not against metrology truth.
        ideal = raw["disp_q"]
        target = ideal<6144
        has_native = reliable(q,c)&((c&192)==192)
        for tag,mask in [("trusted",has_native),("also_axial",has_native&((c&1)==1))]:
            valid = mask&target
            diff = np.abs(q[valid].astype(np.int32)-ideal[valid])/64.
            paired[tag] = dict(available=int(target.sum()), valid=len(diff),
                median_px=float(np.median(diff)) if diff.size else None,
                large=int((diff>1.).sum()))
    raw["disp_q"],raw["conf"] = q,c
    raw.flags.writeable = False
    return meta,raw,cam,truth,paired


def select(build,trial):
    require(re.fullmatch(r"(?:smoke|full)_\d{8}_\d{6}_\d{6}",trial),"trial ID")
    cache = build/trial
    info = get(cache/"index.json")
    signature = verify(build)
    require(info["versions"]==signature and info["rtl"] and not info["board"] and
            info["synthetic"] and not info["camera"],"wrong trial")
    expected = list(dataset())
    if trial.startswith("smoke"):
        expected = expected[:1]
    require([(e["kind"],e["index"]) for e in info["rows"]]==expected,"case order")
    return cache, info, dict(**signature, index=sha(cache/"index.json"))


def run(build,trial):
    cv2.setNumThreads(1)
    require(native.connect(),"build native geometry")
    cache,info,signature = select(build,trial)
    pinned = versions()
    total,published,why = Counter(),Counter(),Counter()
    records = []
    for e in info["rows"]:
        meta,raw,cam,truth,paired = replay(cache,e)
        try:
            result = evidence.inspect(raw,cam).model
        except measure.NUMERIC as exc:
            result = dict(reason=str(exc))
        k = meta["kind"]
        total[k]+=1
        row = dict(**meta,pairs=paired,ccl_error_cycles=sum(e["loc_bad_cycles"]))
        if "dims" in result:
            published[k]+=1
            row["measured"] = result["dims"]
            if k=="independent":
                row["error_pct"] = (100.*(np.array(result["dims"])/truth-1.)).tolist()
        else:
            row["reason"] = result["reason"]
            why[result["reason"]]+=1
        records.append(row)
        if len(records)%10==0:
            print(len(records),dict(published),flush=True)
    require(versions()==pinned and select(build,trial)[2]==signature,"inputs changed")
    path = RESULTS/("metric_score_"+stamp()+".json")
    print(path.name,store(path,dict(build=build.name,trial=trial,source=pinned,signature=signature,
        score=sha(Path(__file__)),rows=records,total=dict(total),published=dict(published),
        synthetic=True,live=False,rtl=True,measured_camera=False)))
    print(dict(total),dict(published),why)
    for tag in ("trusted","also_axial"):
        data = [r["pairs"][tag] for r in records if tag in r["pairs"]]
        used = sum(r["valid"] for r in data)
        print(tag,"fraction",used/max(1,sum(r["available"] for r in data)),"large",
              sum(r["large"] for r in data)/max(1,used))
    require(not any(published[key] for key in total if key!="independent"),"false publication")


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("build")
    parser.add_argument("trial")
    args = parser.parse_args()
    run(trial_path(args.build),args.trial)
