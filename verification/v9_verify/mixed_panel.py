"""Mixed-pixel panel fit on the existing declared VGA development bank."""
import os
for name in ("NUMBA_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS","OPENBLAS_NUM_THREADS"):os.environ[name]="1"
from surface_context import (ROOT,SIM,OUT,Path,PIN,datetime,scenes,read_pixels,check,sha,sources,signature,
                             json,controls,scene,save,np,cv2,collections,argparse,re)
from mixed_panel_v9 import trial,NAME
from temporal_report import LIMITS,err
HERE=Path(__file__).resolve()


def inputs():
    paths=[HERE,HERE.with_name("temporal_report.py"),HERE.with_name("surface_context.py"),PIN]
    paths.extend(ROOT/"software/host_pc"/(n+"_v9.py") for n in (
        "mixed_panel","visible_faces","tangent_cuboid","stereo_support","rigid_kernels","panel_pose",
        "optical_meter","panel_policy","face_witness","contest_precision","metrology"))
    return dict(sources(),**{f.relative_to(ROOT).as_posix():sha(f) for f in paths})


def predict(folder,write):
    pinned=inputs()
    data={}
    for name,row,loc in scenes():
        path=folder/name
        fresh=dict(reason="unlocated")
        if loc["found"]:
            left,right,q,c=frame=read_pixels(row["raw"])
            fresh=trial((left,right),q,c,row["cal"],loc)
            check(signature(frame)==row["raw"],"changed picture")
        if write:save(path,fresh)
        check(json.loads(path.read_bytes())==fresh,"changed prediction")
        data[name]=dict(key=row["key"],shape=row["shape"],raw=row["raw"],sha=sha(path))
        if len(data)%50==0:print(len(data),flush=True)
    check(len(data)==572 and pinned==inputs(),"scope")
    return dict(sources=pinned,method=NAME,files=data,train_only=True,physical=False)


def summary(rows):
    raised=[r for r in rows if r["raised"]]
    out={"n":len(raised),"flat":len(rows)-len(raised),"rejections":dict(collections.Counter(
        r["reason"] for r in raised if r["reason"]))}
    for key in ("old","initial","mixed","converged","prior","select","joint"):
        values=[r[key] for r in raised if r.get(key)]
        failures=[v["name"] for v in values if not v["ok"]]
        out[key]=dict(valid=len(values),good=len(values)-len(failures),bad=len(failures),miss=len(raised)-len(values),
            failed=failures,within1=sum(r["worst"]<1. for r in values),errors_pct=np.percentile(
                np.abs([v["delta"] for v in values]),[50,90],axis=0).tolist() if values else [])
    shared=[r for r in raised if r.get("mixed") and r.get("old")]
    out["matched"]=dict(n=len(shared),old=sum(r["old"]["ok"] for r in shared),new=sum(r["mixed"]["ok"] for r in shared))
    return out


def score(folder):
    index=folder/"index.json"
    raw=json.loads(index.read_bytes())
    env=controls()
    bench=json.loads(PIN.read_bytes())
    previous={f'{r["scope"]}_{r["group"]}_{r["index"]}.json':r for r in bench["rows"]}
    rows={}
    groups=collections.defaultdict(list)
    for name,d in raw["files"].items():
        path=folder/name
        check(sha(path)==d["sha"],"modified result")
        fit=json.loads(path.read_bytes())
        z,ref=scene(d,env)
        scope,g,i=d["key"]
        old=previous[name]
        check(old["input"]==d["raw"] and old["raised"]==bool(ref),"wrong image")
        r=dict(key=d["key"],z=z,raised=bool(ref),reason=fit.get("reject") or fit.get("reason"))
        if ref:
            def dims(v):return [max(v[3:5]),min(v[3:5]),v[5]]
            def compare(a):
                truth=list(ref[0]["dims"])
                return dict(err(list(a),truth,LIMITS[z]),name=name,dims=list(a))
            for a,b in (("old","numeric"),("prior","prior")):
                if old[b]:
                    r[a]=compare(old[b]["dims"])
                    check(r[a]["ok"]==old[b]["passed"],"different prior score")
            if "start" in fit:r["initial"]=compare(dims(fit["start"]))
            if "q" in fit:
                r["mixed"]=compare(dims(fit["q"]))
                if fit["fit"]["converged"]:r["converged"]=r["mixed"]
            if fit.get("proven"):r["select"]=r["mixed"]
            r["joint"]=r.get("prior") or r.get("select")
        else:check(not fit.get("proven"),"flat target produced dimensions")
        rows[name]=r
        for tag in ("all",g,str(z)):groups[scope+"."+tag].append(r)
        groups["range."+str(z)].append(r)
    return dict(index=sha(index),groups={k:summary(v) for k,v in groups.items()},rows=rows,train_only=True,
                published=False,physical=False)


def main():
    cv2.setNumThreads(1)
    p=argparse.ArgumentParser()
    p.add_argument("--check",type=Path)
    args=p.parse_args()
    if args.check:
        f=args.check.resolve()
        check(f.parent==OUT and re.fullmatch(r"mixed_panel_\d{8}_\d{6}_\d{6}\.json",f.name),"receipt")
        folder=SIM/f.stem
    else:
        folder=SIM/("mixed_panel_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        f=OUT/(folder.name+".json")
    print(folder,flush=True)
    data=predict(folder,not args.check)
    idx=folder/"index.json"
    if not args.check:save(idx,data)
    check(json.loads(idx.read_bytes())==data,"different index")
    result=score(folder)
    if not args.check:save(f,result)
    check(json.loads(f.read_bytes())==result,"different result")
    for scope in ("legacy","transfer","nominal","offset","wire"):
        s=result["groups"][scope+".all"]
        print(scope,s["n"],s["matched"],[(k,s[k]["good"],s[k]["bad"]) for k in ("old","mixed","prior","joint")])
    print("PASS",f,sha(f))


if __name__=="__main__":main()

