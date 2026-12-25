"""Controlled replay for the two-stage desktop meter.

The inference function takes pixel arrays and calibration. Render parameters
are separated in the scorer. The repeated calibration stress arm deliberately
uses a common perturbed profile, not a label-dependent calibration.
"""
from surface_bank import (np,cv2,SIM,OUT,ROOT,views,signature,Path,json,sha,save,datetime,check,quant)
from surface_assess import hashes as location_sources
from panel_controls import (audit as scene_audit,raw,paths as render_sources,assumptions,wait_memory)
from camera_predictions import hashes as camera_sources
from compare_runtime_fit import score
from contest_record_v9 import dump
from binocular_meter_v9 import solve,verify_result,POLICY
from quality_bank import observations
from camera_eval import verify_predictions
from surface_bank import TRAIN,WIRE
from object_wire import inputs,VIEWS
import time,collections,argparse,re
import surface_sparse_v9 as detector
HERE=Path(__file__).resolve()
GROUPS=("wire","transfer","legacy","nominal","offset")
N={"wire":12,"transfer":120,"legacy":360,"nominal":120,"offset":120}


def hashes():
    files=[HERE]+[ROOT/"software/host_pc"/(q+".py") for q in ("binocular_meter_v9","panel_policy_v9","contest_measure_v9")]
    files+=[ROOT/"software/host_pc/osc9_surface.cpp"]
    return {**location_sources(detector),**camera_sources(),**render_sources(),
            **{p.relative_to(ROOT).as_posix():sha(p) for p in files}}


def frames(control,groups):
    if any(k in groups for k in GROUPS[:3]):
        for scope,g,i,z,pair,cam,ref in views():
            if scope in groups:yield (scope,g,i),pair,cam
    if "nominal" in groups or "offset" in groups:
        src=scene_audit(control)
        for name in src["files"]:
            n,g=Path(name).stem.split("_")
            data=raw(control,name)
            for k,cam in assumptions().items():
                if k in groups:yield (k,g,int(n)),data,cam


def truths(control,groups):
    truth={}
    if "wire" in groups or "legacy" in groups:
        for t,_ in observations():
            g=t["group"];i=t["index"]
            if "legacy" in groups:truth["legacy",g,i]=t["info"]
            if "wire" in groups and i in VIEWS.get(g,[]):truth["wire",g,i]=t["info"]
    def place(scope,m,n):
        for tag in ("print","plain","parcel"):
            truth[scope,tag,n]=dict(raised=tag!="print",truth=m["dims"],z=m["z"])
    if "transfer" in groups:
        r=json.loads((TRAIN/"predictions.json").read_bytes())
        for j,m in enumerate(json.loads((SIM/r["images"]/"train.json").read_bytes())["design"]):
            place("transfer",m,j)
    if "nominal" in groups or "offset" in groups:
        for j,m in enumerate(scene_audit(control)["design"]):
            for scope in ("nominal","offset"):
                if scope in groups:place(scope,m,j)
    return truth


def prediction(dir,control,groups,run=False):
    check(dir.resolve().parent==SIM and re.fullmatch(r"panel_replay_\d{8}_\d{6}_\d{6}",dir.name),"destination")
    sources=hashes()
    result={}
    for key,data,camera in frames(control,groups):
        name="_".join(map(str,key))+".json"
        target=dir/name
        fp=signature(data)
        if run:
            wait_memory()
            trace={}
            start=time.perf_counter()
            response=solve(*data,camera,trace=trace)
            cost=(time.perf_counter()-start)*1000
            check(signature(data)==fp,"changed input")
            before=trace.get("initial",response)
            if "dimensions_mm" in before:check(before==response,"measured value overwritten")
            record=json.loads(dump(dict(camera=camera,input=fp,prior=before,result=response,ms=cost,trace=trace)))
            save(target,record)
        else:
            record=json.loads(target.read_bytes())
        check(record["input"]==fp and camera==record["camera"] and record["ms"]>=0,"missing input")
        if "dimensions_mm" in record["result"]:verify_result(record["result"],camera)
        result[name]=dict(key=list(key),input=fp,sha256=sha(target))
        if run and (len(result)%20==0 or len(result)==12):print(datetime.now(),key,len(result),flush=True)
    check(len(result)==sum(N[k] for k in groups) and hashes()==sources,"replay changed")
    return dict(train_only=True,physical=False,policy=POLICY,groups=list(groups),sources=sources,
                controls=control.name if control else None,files=result)


def audit(dir):
    record=json.loads((dir/"index.json").read_bytes())
    ctl=SIM/record["controls"] if record["controls"] else None
    check(record==prediction(dir,ctl,record["groups"]),"different inputs or code")
    return record


def evaluation(dir,bank):
    targets=truths(SIM/bank["controls"] if bank["controls"] else None,bank["groups"])
    rows=[]
    for name,entry in bank["files"].items():
        check(entry["sha256"]==sha(dir/name),"different prediction")
        t=json.loads((dir/name).read_bytes())
        scope,g,i=key=entry["key"]
        answer=targets[tuple(key)]
        row=dict(scope=scope,group=g,index=i,z=answer["z"],raised=answer["raised"],ms=t["ms"],
                 sha256=entry["sha256"])
        for k in ("prior","result"):
            pred=t[k]
            a="dimensions_mm" in pred
            v=dict(released=a)
            if a:
                v["branch"]="panels" if pred["quality"]["policy"]==POLICY else "desk"
                v["dims"]=pred["dimensions_mm"]
                if row["raised"]:v.update(score(dict(solved=True,dims=v["dims"]),answer))
            else:v["reason"]=pred.get("panel_reason",pred.get("reason"))
            row[k]=v
        rows.append(row)
    check(len(targets)==len(rows),"dropped view")
    return dict(folder=dir.name,train_only=True,field_verified=False,source=sha(dir/"index.json"),
                policy=POLICY,rows=rows,summary=summary(rows))


def summary(rows):
    result={}
    for scope in GROUPS:
        a=[t for t in rows if t["scope"]==scope]
        if not a:continue
        for g in ["all",*sorted({t["z"] for t in a}),*sorted({t["group"] for t in a})]:
            s=[t for t in a if g in ("all",t["z"],t["group"])]
            p=[t for t in s if t["raised"]]
            n=[t for t in s if not t["raised"]]
            stats=dict(positive=len(p),negative=len(n),p50_p90_ms=quant(t["ms"] for t in s))
            for k in ("prior","result"):
                hits=[t[k] for t in p if t[k]["released"]]
                correct=sum(t["passed"] for t in hits)
                stats[k]=dict(correct=correct,wrong=len(hits)-correct,rejected=len(p)-len(hits),
                              flat=sum(t[k]["released"] for t in n),panels=sum(t["branch"]=="panels" for t in hits),
                              pct=quant(t["pct"] for t in hits),
                              reasons=dict(collections.Counter(t[k].get("reason") for t in p if not t[k]["released"])))
            result[scope+"."+str(g)]=stats
    return result


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    mode=cli.add_mutually_exclusive_group(required=True)
    mode.add_argument("--original",action="store_true")
    mode.add_argument("--controls",type=Path)
    mode.add_argument("--check",type=Path)
    opts=cli.parse_args()
    cv2.setNumThreads(1)
    if opts.check:
        target=opts.check
        bank=json.loads(target.read_bytes())
        folder=SIM/bank["folder"]
        check(bank==evaluation(folder,audit(folder)),"different summary")
    else:
        folder=SIM/("panel_replay_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        print(folder,flush=True)
        groups=GROUPS[3:] if opts.controls else GROUPS[:3]
        save(folder/"index.json",prediction(folder,opts.controls,groups,True))
        bank=evaluation(folder,json.loads((folder/"index.json").read_bytes()))
        target=OUT/(folder.name+".json")
        save(target,bank)
    print("PASS",target,sha(target))
    for k,a in bank["summary"].items():
        if k.endswith(".all"):
            print(k,a["positive"],a["negative"],
                  *(tuple(a[m][name] for name in ("correct","wrong","rejected","flat","panels")) for m in ("prior","result")),
                  a["p50_p90_ms"])
