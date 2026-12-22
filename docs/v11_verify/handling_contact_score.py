"""Independent static branches on the completed synthetic FPGA matching matrix.

No oracle field may reach a solver. The loader binds bit-true pixels, caller
configuration, exposure ordering and solver versions before decoding labels.
"""
import argparse
from pathlib import Path
from collections import Counter
from dev_pixels import ROOT,RESULTS,cv2,np,sha,get,stamp,store,require
import handling_rig_score as base
from handling_trial import rig,trial_path,resolve,capacity
from room_verify import pixels,brief
from geometry_v11 import measure,burst
from geometry_v11.optics import bootstrap,native
from geometry_v11.quality import contact,contact_check,face_planes
from geometry_v11.studio import inspection


def bindings(folder):
    alt=[Path(__file__),Path(base.__file__),Path(inspection.__file__),Path(contact.__file__),
         Path(contact_check.__file__),Path(face_planes.__file__)]
    extra={p.relative_to(ROOT).as_posix():sha(p) for p in alt}
    return dict(primary=base.versions(folder),extra=extra)


def solve(raw,cam):
    motion=burst.check([(r["raw_left"].copy(),r["raw_right"].copy()) for r in raw])
    if motion>1.:raise ValueError("motion")
    box,log=inspection.reconstruct(raw,cam)
    if box is None:return dict(reason=log["combined"])
    require(log["route"]=="review" and log["accelerated"] and log["visibility"]=="checked","unknown static solve")
    sub=log["contact"]
    return dict(model=brief(box),test=brief(sub.get("model",box)),kind=sub["kind"],
                applied=sub["applied"],reason=sub.get("reason",""))


def predict(folder):
    before=bindings(folder)
    rows=base.table(folder)
    predictions=[]
    for i in range(rig.SIZE):
        capacity()
        frames=pixels(folder,i,0,rows[(i,0)])
        try:out=solve(frames,rig.CAM)
        except measure.NUMERIC as exc:out=dict(reason=str(exc)[:72])
        predictions.append(out)
        if (i+1)%8==0:print(i+1,flush=True)
    require(before==bindings(folder),"changed solver")
    f=RESULTS/("handling_static_"+stamp()+".json")
    sig=store(f,dict(software=before,rows=predictions,synthetic=True,camera=False))
    print(f.name,sig,flush=True)
    return f,sig


def score(folder,f,sig):
    require(f.resolve()==f and f.parent==RESULTS and sha(f)==sig,"wrong run")
    data=get(f)
    require(data["synthetic"] and not data["camera"] and data["software"]==bindings(folder)
            and len(data["rows"])==rig.SIZE,"wrong prediction")
    counts=Counter()
    by_kind={}
    details=[]
    for i,r in enumerate(data["rows"]):
        truth=rig.world(i)
        band=truth["band"]
        hit="model" in r
        row=dict(i=i,ok=hit,reason=r.get("reason"),mode=truth["mode"],band=band)
        details.append(row)
        if not truth["positive"]:
            counts["negative"]+=1
            if hit:counts["false"]+=1
            continue
        counts["positive"]+=1
        if not hit:continue
        counts["seen"]+=1
        name=r["kind"] if r["applied"] else "unchanged"
        counts[name]+=1
        er={}
        for key in ("model","test"):
            model=r[key]
            ratio=np.array(model["dims"])/truth["dimensions"]
            delta=100.*(np.r_[ratio,np.prod(ratio),model["rig_range_mm"]/rig.RANGE[band]]-1.)
            passed=bool(max(abs(delta[:3]))<(1.,1.5,2.,3.)[band])
            counts["pass_"+key]+=int(passed)
            er[key]=delta
        bundle=dict(kind=name,main=er["model"].tolist(),alternative=er["test"].tolist())
        row.update(bundle)
        for kind in ("all",name):
            by_kind.setdefault(kind,[]).append(bundle)
    metrics={}
    for kind,rows in by_kind.items():
        entries={key:np.abs(np.array([r[key] for r in rows])) for key in ("main","alternative")}
        metrics[kind]={k:np.percentile(v,[50,90],axis=0).tolist() for k,v in entries.items()}
        a,b=entries.values()
        row=metrics[kind]
        row.update(n=len(rows),better=int(np.sum(b[:,:3].max(1)<a[:,:3].max(1))),
                   worse=int(np.sum(b[:,:3].max(1)>a[:,:3].max(1))))
        print(kind,len(rows),row["better"],row["worse"],
              np.round(row["main"][0],2),np.round(row["alternative"][0],2))
    print(dict(counts))
    out=RESULTS/("handling_static_score_"+stamp()+".json")
    print(out.name,store(out,dict(prediction=f.name,digest=sig,synthetic=True,camera=False,
         counts=dict(counts),metrics=metrics,details=details)))
    require(not counts["false"] and counts["seen"]>0,"unsafe or unusable output")


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("build")
    cli.add_argument("trial")
    args=cli.parse_args()
    cv2.setNumThreads(1)
    require(native.connect(),"native")
    root=resolve(trial_path(args.build),args.trial)
    score(root,*predict(root))
