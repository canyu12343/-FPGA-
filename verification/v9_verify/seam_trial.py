"""Paired seam and rejection diagnosis using the fixed development frame roster.

Record every attempt before reading labels for scoring. Neither the baseline
nor the active station is changed by this offline comparison.
"""
from face_trial import (np,cv2,Path,json,sha,ROOT,OUT,SIM,check,signature,truths,frames,score,save,
    re,datetime,time,collections,argparse,dump,N,BASE,CONTROLS,checked_bank,parent,seal)
from crease_depth_v9 import certify,NAME
HERE=Path(__file__).resolve()
PIN=OUT/"optical_meter_20261220_204543_448937.json"


def inputs():
    files=[PIN,HERE,HERE.with_name("face_trial.py"),HERE.with_name("test_crease_depth.py"),
        HERE.with_name("compare_runtime_fit.py"),ROOT/"software/host_pc/crease_depth_v9.py",ROOT/"software/host_pc/camera_envelope_v9.py"]
    return {**seal(),**{p.relative_to(ROOT).as_posix():sha(p) for p in files}}


def run(folder,check_only):
    src=inputs()
    bank,index=parent(PIN)
    all_predictions={}
    for target in BASE:
        root,group=checked_bank(target)
        for key,data,camera in frames(CONTROLS,group["groups"]):
            name="_".join(map(str,key))+".json"
            a=index["files"][name]
            check(list(key)==a["key"] and signature(data)==a["input"] and sha(bank/name)==a["sha256"]
                  and sha(root/name)==a["prior"]==group["files"][name]["sha256"],"different input")
            source=json.loads((root/name).read_bytes())
            check(source["camera"]==camera,"different optics")
            first=source["trace"].get("first",{})
            record=json.loads((bank/name).read_bytes())
            prior=source["prior"]
            if "dimensions_mm" in prior:
                test=dict(status="retained")
            else:
                v=record["meter"]
                if not (v.get("supported") or v.get("reject")=="weak_roof_evidence"):
                    test=dict(status=v.get("reject","not_located"))
                else:
                    result=certify(data[:2],data[2],data[3],camera,record["final"],v)
                    test=dict(status="tested",proof=result)
                    check(signature(data)==a["input"],"changed arrays")
            check(name not in all_predictions,"duplicated scene")
            raw=([first[k+"_mm"] for k in "LWH"] if first.get("valid") else None)
            path=folder/name
            result=json.loads(dump(dict(key=list(key),source=a["input"],parent=a["sha256"],
               raw=raw,prior=prior.get("dimensions_mm"),veto=prior.get("reason"),**test)))
            if check_only:check(json.loads(path.read_bytes())==result,"different measurement")
            else:save(path,result)
            all_predictions[name]=sha(path)
            if len(all_predictions)%100==0:print(datetime.now(),len(all_predictions),flush=True)
    check(inputs()==src and len(all_predictions)==sum(N.values()),"unsealed predictions")
    return dict(files=all_predictions,method=NAME,physical=False,train_only=True,sources=src)


def evaluate(folder,index):
    labels=truths(CONTROLS,tuple(N))
    rows=[]
    for name,h in index["files"].items():
        f=folder/name
        check(sha(f)==h,"modified result")
        p=json.loads(f.read_bytes())
        scope,g,i=key=p["key"]
        a=labels[tuple(key)]
        def scores(dims):
            if not dims:return None
            t=dict(dims=dims)
            if a["raised"]:t.update(score(dict(solved=True,dims=dims),a))
            return t
        base=scores(p["prior"])
        proof=p.get("proof",{})
        step=proof.get("conditional",False)
        strict=proof.get("with_camera_stress",False)
        check(not strict or step,"missing conditional result")
        proposed=scores(proof["dims"]) if step else None
        r=dict(scope=scope,group=g,index=i,z=a["z"],raised=a["raised"],veto=p["veto"] or "retained",
               status=proof.get("reject",p["status"]),raw=scores(p["raw"]),prior=base,conditional=base or proposed,
               additional=proposed,stress=base or (proposed if strict else None))
        rows.append(r)
    def group(v):
        obj=[t for t in v if t["raised"]]
        m=dict(n=len(obj),flat=len(v)-len(obj))
        for k in ["raw","prior","conditional","stress","additional"]:
            a=[t[k] for t in obj if t[k]]
            ok=sum(f["passed"] for f in a)
            m[k]=dict(correct=ok,incorrect=len(a)-ok,rejected=len(obj)-len(a),
                      flat=sum(bool(t[k]) for t in v if not t["raised"]))
        m["cause"]=dict(collections.Counter(t["status"] for t in obj if t["status"]!="retained"))
        return m
    summary={}
    for scope in sorted(N):
        v=[t for t in rows if t["scope"]==scope]
        check(len(v)==N[scope],"missing trials")
        summary[scope+".all"]=group(v)
        for k in ("veto","group","z"):
            for val in sorted(set(t[k] for t in v)):
                summary[scope+"."+k+"."+str(val)]=group([t for t in v if t[k]==val])
    return dict(folder=folder.name,index=sha(folder/"index.json"),train_only=True,blind=False,
           field_verified=False,adopted=False,stress_only_for_extensions=True,summary=summary,rows=rows)


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--check",type=Path)
    args=p.parse_args()
    cv2.setNumThreads(1)
    if args.check:
        path=args.check.resolve()
        check(path.parent==OUT and re.fullmatch(r"crease_raster_\d{8}_\d{6}_\d{6}\.json",path.name),"invalid folder")
        folder=SIM/path.stem
    else:
        folder=SIM/("crease_raster_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        print(folder,flush=True)
        path=OUT/(folder.name+".json")
    index=run(folder,bool(args.check))
    if args.check:check(json.loads((folder/"index.json").read_bytes())==index,"different file bank")
    else:save(folder/"index.json",index)
    d=evaluate(folder,index)
    if args.check:check(json.loads(path.read_bytes())==d,"results differ")
    else:save(path,d)
    for scope in sorted(N):
        a=d["summary"][scope+".all"]
        print(scope,a["prior"],a["additional"],a["stress"])
    print("PASS",path,sha(path))


if __name__=="__main__":main()

