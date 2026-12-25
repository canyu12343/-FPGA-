"""Face-constrained rigid estimation, audited on existing TRAIN images only.

The frame solver cannot access the annotations or the scope/filename.
A release below is a provisional, conditional decision. Never a field reading.
"""
from optical_trial import (np,cv2,Path,json,sha,ROOT,OUT,SIM,check,signature,truths,frames,score,save,
    re,datetime,time,collections,argparse,dump,wait_memory,N,BASE,CONTROLS,seal,checked_bank,valid_proof)
from panel_policy_v9 import pose,common_region
from udp_contest_v9 import reliable
from rigid_stereo_fit_v9 import estimate
from camera_envelope_v9 import sensitivity
from contest_precision_v9 import budget
HERE=Path(__file__).resolve()
MODE="consensus"


def parent(path):
    check(path.resolve().parent==OUT.resolve() and re.fullmatch(r"optical_meter_\d{8}_\d{6}_\d{6}\.json",path.name),
          "invalid parent")
    a=json.loads(path.read_bytes())
    bank=SIM/path.stem
    m=bank/"index.json"
    idx=json.loads(m.read_bytes())
    check(a["folder"]==bank.name and sha(m)==a["index"] and a["train_only"] and not a["field_verified"]
          and not a["station_changed"] and idx["sources"]==seal() and idx["train_only"]
          and not idx["physical"] and len(idx["files"])==sum(N[i] for i in idx["groups"]),
          "different optical run")
    return bank,idx


def frozen(path):
    files=[HERE,path,ROOT/"verification/v9_verify/compare_runtime_fit.py"]
    files.extend(ROOT/"software/host_pc"/(k+".py") for k in ("camera_envelope_v9","rigid_stereo_fit_v9",
        "edge_bundle_v9","outline_statistics_v9","desk_registration_v9","contest_precision_v9","silhouette_v71"))
    return {**seal(),**{f.relative_to(ROOT).as_posix():sha(f) for f in files}}


def predict(data,cam,prior,location):
    l,r,q,c=data
    if "dimensions_mm" in prior["prior"]:return dict(status="retained")
    if not location["found"]:return dict(status="unlocated")
    if "first" not in prior["trace"]:return dict(status="no_first_pass")
    q=np.where(reliable(q,c),q,65535).astype("<u2")
    t=time.perf_counter()
    fit=estimate((l,r),q,c,cam,location,prior["trace"]["first"],MODE)
    return dict(status="estimated",fit=fit,ms=(time.perf_counter()-t)*1000.)


def audit(value,prior,location,cam,shape):
    if location["found"]:check(valid_proof(location),"missing position evidence")
    observed=value["status"]
    expected=("retained" if "dimensions_mm" in prior["prior"] else
              "unlocated" if not location["found"] else
              "no_first_pass" if "first" not in prior["trace"] else "estimated")
    check(observed==expected,"selection mismatch")
    if observed=="retained":
        a=prior["prior"]
        return dict(model=a,dims=a["dimensions_mm"],accepted=True)
    v=value.get("fit",{})
    if "q" not in v:
        check(not v.get("supported"),"accepted without shape")
        return
    try:dims,m=pose(v,cam)
    except ValueError:
        if v.get("supported"):raise
        return
    check(np.isfinite(dims).all() and min(dims)>0.,"bad shape")
    if v.get("supported"):
        o=common_region(location,m,shape)
        check(abs(v["overlap"]-o)<1.e-6 and "reject" not in v and v["fit"]["penalty"]==MODE,
              "unmatched location")
        check(any(a["axis"]==2 and a["disparity"]-a["desk"]>5*a["uncertainty"] for a in v["faces"])
            and v["observed"]["support"]>=.62 and v["observed"]["coverage"]>=.5 and
            len(v["fit"]["residuals"])==len(v["faces"]) and max(map(abs,v["fit"]["residuals"]))<=3
            and min(v["fit"]["gains"])>0 and len(v["stress_pct"])==4 and
            all(0.<s<budget(v["roof"]["median_mm"]) for s in v["stress_pct"]),"weak rigid solution")
    return dict(model=m,dims=dims,accepted=v["supported"])


def process(folder,path,run):
    bank,idx=parent(path)
    deps=frozen(path)
    files={}
    for target in BASE:
        d,src=checked_bank(target)
        groups=[k for k in src["groups"] if k in idx["groups"]]
        if not groups:continue
        for key,data,cam in frames(CONTROLS,groups):
            name="_".join(map(str,key))+".json"
            a,b=src["files"][name],idx["files"][name]
            check(list(key)==a["key"]==b["key"] and signature(data)==a["input"]==b["input"]
                and sha(d/name)==a["sha256"]==b["prior"] and sha(bank/name)==b["sha256"],"input binding")
            loc=json.loads((bank/name).read_bytes())["final"]
            prior=json.loads((d/name).read_bytes())
            check(prior["camera"]==cam,"camera binding")
            if run:
                wait_memory()
                result=predict(data,cam,prior,loc)
                check(signature(data)==a["input"],"mutated input")
                save(folder/name,json.loads(dump(result)))
            value=json.loads((folder/name).read_bytes())
            out=audit(value,prior,loc,cam,data[2].shape)
            record=dict(key=list(key),input=a["input"],prior=b["prior"],location=b["sha256"],
                        sha256=sha(folder/name),status=value["status"])
            if out:
                record.update(dims=list(out["dims"]),accepted=out["accepted"],stress=sensitivity(out["model"],cam))
            files[name]=record
            if run and len(files)%40==0:print(datetime.now(),key,len(files),flush=True)
    check(set(files)==set(idx["files"]) and deps==frozen(path),"changed run")
    return dict(parent=path.name,groups=idx["groups"],files=files,sources=deps,mode=MODE,
                train_only=True,physical=False)


def pooled(records):
    def group(v):
        p=[r for r in v if r["raised"]]
        result=dict(total=len(p),flat=len(v)-len(p))
        for branch in ("prior","candidate","numeric"):
            used=[r[branch] for r in p if r[branch]]
            correct=sum(x["passed"] for x in used)
            result[branch]=dict(correct=correct,incorrect=len(used)-correct,rejected=len(p)-len(used),
                 flat=sum(bool(r[branch]) for r in v if not r["raised"]))
        paired=[r for r in p if r["numeric"] and not r["prior"] and r["initial"]]
        result["matched"]=dict(n=len(paired),before=sum(r["initial"]["passed"] for r in paired),
                               after=sum(r["numeric"]["passed"] for r in paired))
        result["rejects"]=dict(collections.Counter(r["reason"] for r in p if not r["candidate"]))
        for branch in ("prior","candidate"):
            v=[r["stress"] for r in p if r[branch]]
            if v:result[branch]["camera_median_pct"]=np.median(v,axis=0).tolist()
        return result
    out={}
    for scope in sorted({r["scope"] for r in records}):
        a=[r for r in records if r["scope"]==scope]
        out[scope+".all"]=group(a)
        for kind in ("group","z"):
            for value in sorted({r[kind] for r in a}):
                out[scope+"."+str(value)]=group([r for r in a if r[kind]==value])
    return out


def evaluate(folder,idx):
    answer=truths(CONTROLS,idx["groups"])
    original={k:SIM/f.stem for f in BASE for k in json.loads(f.read_bytes())["summary"] if k.endswith(".all")}
    rows=[]
    for name,r in idx["files"].items():
        key=tuple(r["key"])
        scope,g,i=key
        t=answer[key]
        source=original[scope+".all"]/name
        check(sha(folder/name)==r["sha256"] and sha(source)==r["prior"],"prediction changed")
        prior=json.loads(source.read_bytes())
        result=json.loads((folder/name).read_bytes())
        v=result.get("fit",{})
        row=dict(scope=scope,group=g,index=i,raised=t["raised"],z=t["z"],status=r["status"],ms=result.get("ms"),
                 input=r["input"],initial=None,prior=None,numeric=None,candidate=None,reason=v.get("reject",r["status"]),
                 faces=[f["axis"] for f in v.get("faces",[])])
        def rate(dims):
            y=dict(dims=dims)
            if t["raised"]:y.update(score(dict(solved=True,dims=dims),t))
            return y
        a=prior["trace"].get("first",{})
        if a.get("valid"):row["initial"]=rate([a[k+"_mm"] for k in "LWH"])
        if "dims" in r:
            row["numeric"]=rate(r["dims"])
            row["stress"]=r["stress"]["worst_pct"]
            if r["accepted"]:row["candidate"]=row["numeric"]
            if r["status"]=="retained":row["prior"]=row["candidate"]
        rows.append(row)
    check(len(rows)==len(answer),"different keys")
    return dict(folder=folder.name,index=sha(folder/"index.json"),train_only=True,field_verified=False,
                station_changed=False,rows=rows,summary=pooled(rows))


def main():
    cli=argparse.ArgumentParser()
    g=cli.add_mutually_exclusive_group(required=True)
    g.add_argument("--parent",type=Path)
    g.add_argument("--check",type=Path)
    opt=cli.parse_args()
    cv2.setNumThreads(1)
    if opt.check:
        path=opt.check
        result=json.loads(path.read_bytes())
        check(re.fullmatch(r"face_meter_\d{8}_\d{6}_\d{6}",result["folder"]) and path.stem==result["folder"],"run id")
        folder=SIM/path.stem
        idx=json.loads((folder/"index.json").read_bytes())
        check(idx==process(folder,OUT/idx["parent"],False),"changed outputs")
        check(evaluate(folder,idx)==result,"score binding")
    else:
        folder=SIM/("face_meter_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        print(folder,flush=True)
        idx=process(folder,opt.parent.resolve(),True)
        save(folder/"index.json",idx)
        result=evaluate(folder,idx)
        path=OUT/(folder.name+".json")
        save(path,result)
    print("PASS",path,sha(path))
    for k,a in result["summary"].items():
        if k.endswith(".all"):
            print(k,a["candidate"],a["matched"])


if __name__=="__main__":main()

