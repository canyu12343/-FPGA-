"""Re-run each frozen development exposure through the live side route.
Separate prediction and scoring. Nothing here opens a socket or loads a capture.
"""
from return_replay import (Path,sha,store,get,acquire,restore,require,m,cv2,time,SIZE,argparse)
import return_replay as previous
import test_side_measure as test


def digest():
    k=test.sm.kernel
    files=[Path(__file__),Path(test.__file__),Path(test.sm.__file__),
           Path(k.__file__),k.SOURCES[0],k.MODULE]
    return dict(previous=previous.digest(),new={p.name:sha(p) for p in files})


def cases(series,label):
    require(label.isalnum(),"specify a new run")
    root,proof,seal,jobs=previous.cases(series,"E2","R1")
    ref=previous.target(root,"R5")
    old=get(ref)
    require(old["code"]==previous.digest() and old["inputs"]==seal and
            old["development"] and not old["physical"],"reference changed")
    return root,proof,sha(ref),jobs,old["rows"],root/("corners_"+label+".json")


def predict(series,label):
    test.build()
    root,_,seal,jobs,_,dest=cases(series,label)
    require(not dest.exists(),"choose a new label")
    frozen=digest()
    _,geom,_=acquire(series)
    out=[]
    for g,i,key,_,_,source in jobs:
        f=restore(root/("group_%02d"%g),source,geom)
        geom.identity(f)
        require(key==m.identity(f),"frame mismatch")
        c=f["certificate"]
        meta=dict(cam=m.camera(geom),dim=m.describe(f)["dim"],
                  loc_ok=c["loc_ok"],loc_error=c["loc_error"])
        start=time.perf_counter()
        v=test.sm.solve(meta,f["raw"])
        ms=1000.*(time.perf_counter()-start)
        test.check(v)
        out.append(dict(group=g,index=i,frame=key,outcome=dict(v,ms=ms)))
    require(frozen==digest(),"solver changed")
    print("SEALED",series,store(dest,dict(physical=False,development=True,code=frozen,
           inputs=seal,rows=out),True),flush=True)


def score(series,label):
    from parcel_score import projected_target,inspect,check_id,table
    root,proof,seal,jobs,base,path=cases(series,label)
    records=get(path)
    require(records["code"]==digest() and records["inputs"]==seal and
            records["development"] and not records["physical"],"unsealed")
    rows=[]
    for (g,i,key,_,_,ref),old,r in zip(jobs,base,records["rows"],strict=True):
        check_id(key,ref)
        require(all((g,i,key)==(v["group"],v["index"],v["frame"]) for v in (r,old)),"crossed ids")
        test.check(r["outcome"])
        truth=projected_target(series,g,i,proof["camera"])
        entry=dict(group=g,index=i,positive=bool(truth),z=truth[1] if truth else 0)
        for who,v in (("reference",old["outcome"]),("candidate",r["outcome"])):
            a=inspect(v,*truth) if truth else dict(returned=bool(v.get("box")),reason=v["reason"],ms=v["ms"])
            entry[who]=dict(a,source=v.get("proposal"),partial=bool(v.get("side_witness")))
        rows.append(entry)
    report=table(rows,series)
    print("SCORED",series,store(root/("corners_score_"+label+".json"),dict(physical=False,
            development=True,code=sha(Path(__file__)),inputs=sha(path),report=report,rows=rows),True),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("action",choices=("predict","score"))
    p.add_argument("series",choices=(*SIZE,"all"))
    p.add_argument("label")
    a=p.parse_args()
    for g in SIZE if a.series=="all" else (a.series,):
        (predict if a.action=="predict" else score)(g,a.label)
