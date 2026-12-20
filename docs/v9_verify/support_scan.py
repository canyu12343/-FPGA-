"""Integer, same-frame support plane before CCL. Locked development frames only.

The first pass records unscored output. Reference geometry, distance and negative
controls are consulted only for scoring the sealed prediction index. This is an
algorithm model, not a timing run and not a camera trial.
"""
from sample_support import (np,cv2,Path,ROOT,OUT,SIM,BASE,PIN,CONTROLS,checked_bank,parent,scene,
    controls,sha,check,inputs,signature,frames,save,re,datetime,collections,json,argparse,N)
from support_hw import fit,gates,filtered,objects,bounds,control
from camera_eval import location
from test_center_xyz import legacy,project,params
HERE=Path(__file__).resolve()
THRESHOLDS=(10,13,15)


def pinned():
    files=[HERE,HERE.with_name("sample_support.py"),HERE.with_name("support_hw.py"),
           HERE.with_name("test_center_xyz.py")]
    return {**inputs(),**{p.relative_to(ROOT).as_posix():sha(p) for p in files}}


def model(q,c):
    p=fit(q,c)
    methods=dict(control=control(q))
    m,fg,_=gates(q,c,p)
    for k in THRESHOLDS:
        s=filtered(fg,k)
        o=objects(s,m,minimum=48,measured=fg)
        methods["t"+str(k)]=dict(ccl=o,rank=None if o["overflow"] else bounds(o))
    return dict(plane=p,methods=methods)


def infer(folder,create,scope):
    src=pinned()
    bank,index=parent(PIN)
    files={}
    all_rows=collections.Counter()
    for target in BASE:
        root,g=checked_bank(target)
        groups=[x for x in g["groups"] if x in scope]
        if not groups:continue
        for key,data,cam in frames(CONTROLS,groups):
            all_rows[key[0]]+=1
            name="_".join(map(str,key))+".json"
            a=index["files"][name]
            check(a["key"]==list(key) and a["input"]==signature(data) and sha(root/name)==a["prior"] and
                  sha(bank/name)==a["sha256"],"changed upstream source")
            check(cam==json.loads((root/name).read_bytes())["camera"],"wrong projection")
            path=folder/name
            row=dict(key=list(key),raw=a["input"],shape=list(data[2].shape),cal=cam)
            if data[2].shape==(480,640):
                row["output"]=model(*data[2:])
            if create:save(path,row)
            check(row==json.loads(path.read_bytes()) and signature(data)==a["input"],"different candidate")
            check(name not in files,"repeated raster")
            files[name]=sha(path)
            if len(files)%100==0:print(datetime.now(),len(files),flush=True)
    check(src==pinned() and all_rows=={k:N[k] for k in scope},"incomplete or modified")
    return dict(files=files,sources=src,scope=list(scope),train_only=True,physical=False)


def candidate_view(a,m,cal):
    o=m["ccl"]
    if m["rank"] is None:
        return dict(found=False,reason="overflow" if o["overflow"] else "no_component")
    x,y,u,v,n,s,t,d=o["rows"][m["rank"]]
    camera=tuple(str(cal[k]) for k in ("fx","fy","cx","cy","baseline_mm"))+(6,)
    if a=="control":xyz=legacy((n,s,t,d),camera)
    else:
        x,y,u,v=2*x,2*y,2*u+1,2*v+1
        err,*xyz=project((n,s*2+n,t*2+n,d),params(camera))
        check(not err,"out-of-bounds projection")
    return dict(found=True,box=[x,y,u,v],xyz_mm=list(xyz))


def evaluate(folder,idx):
    env=controls()
    rows=[]
    skipped=0
    for name,h in idx["files"].items():
        path=folder/name
        check(sha(path)==h,"modified prediction")
        a=json.loads(path.read_bytes())
        if "output" not in a:
            skipped+=1
            continue
        distance,ref=scene(a,env)
        arm=a["output"]
        row=dict(key=a["key"],distance=distance,raised=ref is not None,plane=arm["plane"]["accepted"],scores={})
        for method,m in arm["methods"].items():
            p=candidate_view(method,m,a["cal"])
            z=location(p,*ref[1][-2:]) if ref is not None else dict(found=p["found"])
            row["scores"][method]=dict(z,overflow=m["ccl"]["overflow"],labels=m["ccl"]["labels"])
        rows.append(row)
    def grade(data,k):
        r=[t["scores"][k] for t in data]
        a=[t["scores"][k] for t in data if t["raised"]]
        b=[t["scores"][k] for t in data if not t["raised"]]
        ok=[v["surface_mm"] for v in a if v["localized"]]
        return dict(found=sum(t["found"] for t in a),hit=len(ok),flat_false=sum(t["found"] for t in b),
                    labels_max=max(t["labels"] for t in r),overflow=sum(t["overflow"] for t in r),
                    xyz_mm=np.percentile(ok,[50,90]).tolist() if ok else [])
    def report(data):
        return dict(positive=sum(v["raised"] for v in data),flat=sum(not v["raised"] for v in data),
                    support=sum(t["plane"] for t in data),
                    methods={k:grade(data,k) for k in data[0]["scores"]})
    summary={}
    for scope in idx["scope"]:
        data=[t for t in rows if t["key"][0]==scope]
        if not data:continue
        sub={"all":data}
        for r in data:
            sub.setdefault(str(round(r["distance"]/100)*100)+"mm",[]).append(r)
            sub.setdefault(r["key"][1],[]).append(r)
        summary[scope]={n:report(x) for n,x in sub.items()}
    return dict(folder=folder.name,index=sha(folder/"index.json"),skipped=skipped,scored=len(rows),
                summary=summary,rows=rows,train_only=True,physical=False,pc_changed=False)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--check",type=Path)
    parser.add_argument("--wire",action="store_true")
    a=parser.parse_args()
    cv2.setNumThreads(1)
    scope=["wire"] if a.wire else list(N)
    if a.check:
        path=a.check.resolve()
        check(path.parent==OUT and re.fullmatch(r"support_hw_\d{8}_\d{6}_\d{6}\.json",path.name),"receipt")
        folder=SIM/path.stem
        scope=json.loads((folder/"index.json").read_bytes())["scope"]
        check(scope==list(N) or scope==["wire"],"wrong groups")
    else:
        folder=SIM/("support_hw_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        folder.mkdir()
        path=OUT/(folder.name+".json")
    print(folder,flush=True)
    idx=infer(folder,not a.check,scope)
    if not a.check:save(folder/"index.json",idx)
    check(idx==json.loads((folder/"index.json").read_bytes()),"index change")
    report=evaluate(folder,idx)
    if not a.check:save(path,report)
    check(report==json.loads(path.read_bytes()),"receipt change")
    for k,v in report["summary"].items():
        stats=v["all"]
        print(k,stats["positive"],stats["flat"],{n:(a["hit"],a["flat_false"],a["overflow"])
                                               for n,a in stats["methods"].items()},flush=True)
    print("PASS",path,sha(path))


if __name__=="__main__":main()
