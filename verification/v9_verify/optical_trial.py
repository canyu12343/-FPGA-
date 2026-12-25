"""Locked TRAIN rasters. Replay the original location and registered plane fits.

The solver sees observed pixels, raw Q6 and camera information. Ground truth
and distance buckets are used only after writing the prediction index.
"""
from meter_replay import (np,cv2,Path,json,sha,ROOT,OUT,SIM,check,signature,truths,frames,score,save,hashes as inputs,
                          re,datetime,time,collections,argparse,dump,wait_memory,N,scene_audit)
from surface_bank import stats,score_one,views,reference
from surface_trial import validate
from surface_consensus_v9 import (propose,confirm,challenged,valid_proof,METHOD)
from optical_meter_v9 import measure,METHOD as FIT
from panel_policy_v9 import accept
HERE=Path(__file__).resolve()
BASE=[OUT/"panel_replay_20261220_200248_416501.json",OUT/"panel_replay_20261220_201507_055976.json"]
CONTROLS=SIM/"panel_controls_20261220_195615_987593"


def seal():
    sources=[HERE,*BASE]
    sources.extend(ROOT/"software/host_pc"/(k+".py") for k in ("optical_meter_v9","surface_consensus_v9",
                                                     "stereo_support_v9","distributed_desk_v9"))
    return {**inputs(),**{p.relative_to(ROOT).as_posix():sha(p) for p in sources}}


def checked_bank(f):
    b=json.loads(f.read_bytes())
    folder=SIM/b["folder"]
    p=folder/"index.json"
    m=json.loads(p.read_bytes())
    check(sha(p)==b["source"] and m["sources"]==inputs() and b["train_only"] and not b["field_verified"],
          "not the same preceding run")
    return folder,m


def predict(data,cam,first):
    left,right,q,c=data
    begin=time.perf_counter()
    original=propose(q,c,cam,(left,right))
    final=confirm(original,q,c,cam,(left,right))
    pos_time=(time.perf_counter()-begin)*1000.
    meter={}
    if "dimensions_mm" not in first and final["found"]:
        t=time.perf_counter()
        meter=measure((left,right),q,c,cam,final)
        if meter["supported"]:
            try:
                accept(meter,final,cam,q.shape,first["reason"])
            except ValueError as e:
                meter.update(supported=False,reject=str(e))
        meter["ms"]=(time.perf_counter()-t)*1000.
    return dict(original=original,final=dict(final,ms=pos_time),meter=meter)


def predict_bank(folder,target,want,run):
    bank,source=checked_bank(target)
    groups=tuple(k for k in source["groups"] if k in want)
    if not groups:return {}
    parts={}
    for key,data,cam in frames(CONTROLS,groups):
        name="_".join(map(str,key))+".json"
        entry=source["files"][name]
        check(sha(bank/name)==entry["sha256"] and signature(data)==entry["input"],"base sample")
        prior=json.loads((bank/name).read_bytes())
        check(prior["camera"]==cam and prior["input"]==entry["input"],"base optical profile")
        if run:
            wait_memory()
            result=predict(data,cam,prior["prior"])
            check(signature(data)==entry["input"],"changed raster")
            result=json.loads(dump(result))
            save(folder/name,result)
        value=json.loads((folder/name).read_bytes())
        a,b=value["original"],value["final"]
        validate(a,cam,data[2].shape)
        validate(b,cam,data[2].shape)
        if b["found"]:check(valid_proof(b) and a["found"],"missing confirmation")
        if "location" in prior["trace"]:
            check({k:v for k,v in a.items() if k!="ms"}==
                  {k:v for k,v in prior["trace"]["location"].items() if k!="ms"},"location mismatch")
        if value["meter"].get("supported"):
            accept(value["meter"],b,cam,data[2].shape,prior["prior"]["reason"])
        parts[name]=dict(key=list(key),sha256=sha(folder/name),prior=entry["sha256"],input=entry["input"])
        if run and len(parts)%40==0:print(datetime.now(),key,len(parts),flush=True)
    check(len(parts)==sum(N[k] for k in groups),"missing inputs")
    return parts


def index(folder,groups,run):
    deps=seal()
    files={}
    for target in BASE:files.update(predict_bank(folder,target,groups,run))
    check(len(files)==sum(N[k] for k in groups) and seal()==deps,"bad manifest")
    return dict(files=files,train_only=True,physical=False,groups=groups,sources=deps)


def pooled(rows):
    def measure_stats(s):
        p=[t for t in s if t["raised"]]
        out=dict(total=len(p),flats=len(s)-len(p))
        for k in ("prior","candidate","numeric"):
            r=[t[k] for t in p if t[k]]
            hit=sum(t["passed"] for t in r)
            out[k]=dict(correct=hit,incorrect=len(r)-hit,rejected=len(p)-len(r),
                        flat=sum(bool(t[k]) for t in s if not t["raised"]))
        for k in ("original","final"):out[k]=stats(s,k)
        out["reasons"]=dict(collections.Counter(t.get("reason") for t in p if t.get("reason")))
        return out
    answer={}
    for scope in sorted({r["scope"] for r in rows}):
        s=[r for r in rows if r["scope"]==scope]
        answer[scope+".all"]=measure_stats(s)
        for k in sorted({r["group"] for r in s}):
            answer[scope+"."+k]=measure_stats([r for r in s if r["group"]==k])
        for z in sorted({r["z"] for r in s}):
            answer[scope+"."+str(z)]=measure_stats([r for r in s if r["z"]==z])
    return answer


def evaluate(folder,idx):
    answers=truths(CONTROLS,idx["groups"])
    refs={}
    if set(idx["groups"])&{"legacy","wire","transfer"}:
        refs.update({(k,g,i):a for k,g,i,_,_,_,a in views()})
    if set(idx["groups"])&{"nominal","offset"}:
        for i,m in enumerate(scene_audit(CONTROLS)["design"]):
            for scope in ("nominal","offset"):
                for g in ("plain","parcel","print"):
                    refs[scope,g,i]=reference(m)[-2:] if g!="print" else None
    before={}
    for f in BASE:
        b=json.loads(f.read_bytes())
        for a in b["rows"]:before[a["scope"],a["group"],a["index"]]=a["prior"]
    rows=[]
    for name,m in idx["files"].items():
        key=tuple(m["key"])
        scope,g,i=key
        check(sha(folder/name)==m["sha256"],"changed prediction")
        record=json.loads((folder/name).read_bytes())
        truth=answers[key]
        ref=refs[key]
        check((ref is not None)==truth["raised"],"role")
        row=dict(scope=scope,group=g,index=i,raised=truth["raised"],z=truth["z"],input=m["input"])
        for k in ("original","final"):
            a=record[k]
            row[k]=dict(prediction=a,scores=score_one(a,ref))
        prior=before[key]
        row["prior"]=row["candidate"]=row["numeric"]=None
        if prior["released"]:
            row["prior"]=row["candidate"]=row["numeric"]=prior
        else:
            candidate=record["meter"]
            if "q" in candidate:
                q=candidate["q"]
                dims=[*sorted(q[3:5],reverse=True),q[5]]
                row["numeric"]=dict(dims=dims)
                if row["raised"]:row["numeric"].update(score(dict(solved=True,dims=dims),truth))
                if candidate.get("supported"):row["candidate"]=row["numeric"]
            if not row["candidate"]:
                row["reason"]=candidate.get("reject","no_confirmed_location")
        rows.append(row)
    check(len(rows)==len(answers),"different keys")
    return dict(folder=folder.name,index=sha(folder/"index.json"),train_only=True,
                field_verified=False,station_changed=False,location=METHOD,meter=FIT,
                rows=rows,summary=pooled(rows))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--controls",action="store_true")
    cli.add_argument("--check",type=Path)
    o=cli.parse_args()
    cv2.setNumThreads(1)
    if o.check:
        t=o.check
        base=json.loads(t.read_bytes())
        folder=SIM/base["folder"]
        idx=json.loads((folder/"index.json").read_bytes())
        check(idx==index(folder,idx["groups"],False),"bad prediction hashes")
        check(base==evaluate(folder,idx),"different scoring")
    else:
        groups=["nominal","offset"]
        if not o.controls:groups+=["wire","transfer","legacy"]
        folder=SIM/("optical_meter_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        print(folder,flush=True)
        idx=index(folder,groups,True)
        save(folder/"index.json",idx)
        base=evaluate(folder,idx)
        t=OUT/(folder.name+".json")
        save(t,base)
    print("PASS",t,sha(t))
    for k,s in base["summary"].items():
        if k.endswith(".all"):
            print(k,*(tuple(s[w][a] for a in ("localized","flat_found")) for w in ("original","final")),
                  s["candidate"],s["numeric"]["correct"])

