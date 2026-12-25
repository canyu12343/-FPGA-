"""Compare independent and warm optical fits on unlabelled RTL development streams."""
from confidence_predict import (get,sha,store,require,Path,cv2,np,argparse,time,source,folder,
    m,fs,table_native,native,rad,load,pins as original,check as majority,monitor)
from geometry_v11 import verified_bench as verified,desk_contrast as vote


def pins():
    return dict(parent=original(),here={p.name:sha(p) for p in
            (Path(__file__),Path(verified.__file__),Path(vote.__file__))})


def check(v,f,desk):
    require(v["frame"]==m.identity(f) and v["empty"]==desk.origin and
        v["accuracy_verified"] is v["inherited_dimensions"] is False,"unbound result")
    if not v.get("box"):return
    data=m.planes(f)
    if v["depth_proof"].get("basis")!="contrast":return majority(v,f,data,desk)
    require(monitor.confirmed(v["solid"]) and vote.valid(v["depth_proof"],v["solid"]),
        "invalid contrast result")
    try:fs.depth_proof(v["box"],data,desk.cam)
    except ValueError as exc:require(str(exc)=="depth_conflict","invalid subset")
    else:raise ValueError("not a native conflict")
    proof,wall=vote.competing(v["box"],data,desk)
    require(proof==v["depth_proof"] and wall==v["solid"],"inconsistent proof")


def measure(engine,f):
    v=engine.read(f)
    check(v,f,engine.desk)
    return v


def run(name,label,mode,groups,stride):
    require(name in ("Handle1","Move1") and label.isalnum() and table_native.attach() and
           native.attach() and rad.attach() and stride in (1,2,3,4),"setup")
    cv2.setNumThreads(1)
    root=folder(name)
    geom,proof,short=source(root)
    code=pins()
    first=1 if short else 15
    for k in groups:
        require(0<=k<(8 if short else 28),"group")
        g=root/("group_%02d"%k)
        path=g/("verified_"+label+".json")
        args=dict(pins=code,mode=mode,stride=stride,first=first,physical=False,development=True,
            input=sha(g/"summary.json"),parent=sha(g/"handling_A.json"))
        if path.exists():
            a=get(path)
            require(all(a[key]==v for key,v in args.items()),"stale prediction")
            continue
        frames,desk=load(root,geom,proof,short,k)
        engine=verified.Session(desk,geom,mode)
        rows=[dict(idx=i,v=measure(engine,frames[i])) for i in range(first,len(frames),stride)]
        require(pins()==code,"source drift")
        digest=store(path,dict(args,rows=rows,empty=desk.origin),True)
        print(name,mode,k,len(rows),sum(bool(r["v"].get("box")) for r in rows),
            sum(r["v"].get("depth_proof",{}).get("basis")=="contrast" for r in rows),digest,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("label")
    p.add_argument("--mode",choices=verified.MODES,default="guarded")
    p.add_argument("--stride",type=int,default=1)
    p.add_argument("--groups",nargs="+",required=True,type=int)
    run(**vars(p.parse_args()))
