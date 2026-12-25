"""Paired development replay on the same arrays. Immutable v9.6 outputs are reused
except for their unsuccessful searches. A previous explicit flat-plane veto is final.
Every candidate is bound to its camera, input hash and earlier predictions.
"""
from optical_trial import (np,cv2,Path,json,sha,ROOT,OUT,SIM,check,signature,frames,save,truths,
        datetime,time,collections,argparse,dump,wait_memory,N,BASE,CONTROLS,validate,score_one,
        stats,reference,views,scene_audit,checked_bank)
from face_trial import parent
import surface_relief_v9 as detector
from surface_realtime_v9 import FAIL
HERE=Path(__file__).resolve()
PIN=OUT/"optical_meter_20261220_204543_448937.json"


def frozen():
    bank,idx=parent(PIN)
    files=[HERE,PIN,Path(detector.__file__),HERE.with_name("face_trial.py"),bank/"index.json"]
    return bank,idx,{**idx["sources"],**{p.relative_to(ROOT).as_posix():sha(p) for p in files}}


def detect(before,data,cam):
    if before["found"] or before.get("reason")!="no_binocular_elevation":return before
    start=time.perf_counter()
    try:a=detector.rescue(data[:2],*data[2:],cam)
    except FAIL as error:a=dict(before,reason=str(error) or type(error).__name__)
    return dict(a,ms=before["ms"]+(time.perf_counter()-start)*1000.)


def predictions(folder,run):
    bank,idx,deps=frozen()
    files={}
    rerun=0
    for source in BASE:
        d,src=checked_bank(source)
        groups=[k for k in src["groups"] if k in idx["groups"]]
        if not groups:continue
        for key,data,cam in frames(CONTROLS,groups):
            name="_".join(map(str,key))+".json"
            m=idx["files"][name]
            check(sha(bank/name)==m["sha256"] and sha(d/name)==m["prior"] and m["key"]==list(key) and
              json.loads((d/name).read_bytes())["camera"]==cam and signature(data)==m["input"],"input binding")
            before=json.loads((bank/name).read_bytes())["final"]
            keep=before["found"] or before.get("reason")!="no_binocular_elevation"
            rerun+=not keep
            if run:
                if not keep:wait_memory()
                a=detect(before,data,cam)
                check(signature(data)==m["input"],"modified image")
                save(folder/name,json.loads(dump(a)))
            a=json.loads((folder/name).read_bytes())
            validate(a,cam,data[2].shape)
            if keep:check(a==before,"ignored earlier decision")
            else:check(a["ms"]>=before["ms"],"incorrect elapsed time")
            if a["found"]:check(detector.valid_proof(a),"missing evidence")
            files[name]=dict(sha256=sha(folder/name),key=m["key"],input=m["input"],prior=sha(bank/name))
            if run and len(files)%100==0:print(datetime.now(),len(files),rerun,flush=True)
    check(set(files)==set(idx["files"]) and deps==frozen()[-1],"changed experiment")
    return dict(sources=deps,groups=idx["groups"],files=files,parent=bank.name,train_only=True,
                physical=False,attempts=rerun,method=detector.METHOD)


def report(folder,idx):
    bank=SIM/idx["parent"]
    truth=truths(CONTROLS,idx["groups"])
    refs={(k,g,i):a for k,g,i,_,_,_,a in views()}
    for i,m in enumerate(scene_audit(CONTROLS)["design"]):
        for scope in ("nominal","offset"):
            for g in ("plain","parcel","print"):
                refs[scope,g,i]=reference(m)[-2:] if g!="print" else None
    rows=[]
    for name,m in idx["files"].items():
        key=tuple(m["key"])
        scope,g,i=key
        t=truth[key]
        check(t["raised"]==(refs[key] is not None),"role")
        row=dict(scope=scope,group=g,index=i,raised=t["raised"],z=t["z"],input=m["input"])
        check(sha(folder/name)==m["sha256"] and sha(bank/name)==m["prior"],"changed record")
        for k,a in (("before",json.loads((bank/name).read_bytes())["final"]),("after",json.loads((folder/name).read_bytes()))):
            row[k]=dict(prediction=a,scores=score_one(a,refs[key]))
        rows.append(row)
    check(len(rows)==len(truth),"incomplete set")
    summary={}
    for s in idx["groups"]:
        part=[t for t in rows if t["scope"]==s]
        for b in ["all",*sorted({t["group"] for t in part}),*sorted({t["z"] for t in part})]:
            selected=[t for t in part if b=="all" or t["group"]==b or t["z"]==b]
            summary[s+"."+str(b)]={method:stats(selected,method) for method in ("before","after")}
    return dict(folder=folder.name,index=sha(folder/"index.json"),train_only=True,physical=False,
                station_changed=False,summary=summary,rows=rows)


def main():
    cli=argparse.ArgumentParser()
    cli.add_argument("--check",type=Path)
    o=cli.parse_args()
    cv2.setNumThreads(1)
    if o.check:
        path=o.check
        data=json.loads(path.read_bytes())
        folder=SIM/path.stem
        idx=json.loads((folder/"index.json").read_bytes())
        check(idx==predictions(folder,False) and report(folder,idx)==data,"different evidence")
    else:
        folder=SIM/("relief_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        print(folder,flush=True)
        idx=predictions(folder,True)
        save(folder/"index.json",idx)
        data=report(folder,idx)
        path=OUT/(folder.name+".json")
        save(path,data)
    print("PASS",path,sha(path))
    for k,v in data["summary"].items():
        if k.endswith(".all"):
            print(k,*(tuple(w[n] for n in ("localized","found","flat_found")) for w in v.values()))


if __name__=="__main__":main()

