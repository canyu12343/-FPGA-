"""Typed replay boundary for the one-pair method and user-requested static mode.

Use only the generated development sequences, never a capture or blind set.
Geometry receives pixels and the hardware profile, no group ID or size.
"""
from line_replay import (acquire,intake,versions,SIZE,plan,restore,sha,store,get,Path,time,
                          cv2,m,argparse,require,stamp,np)
from geometry_v11 import precision_view as pv, precision_shot as ps, dashboard
from geometry_v11 import bench_witness,stationary,solid_wall,desk_confidence,relief
from collections import Counter


def locked():
    parts=[pv,ps,ps.burst,stationary,solid_wall,desk_confidence,relief,pv.desk_contrast,
           pv.side_measure,pv.visibility,bench_witness]
    sources=[Path(x.__file__) for x in parts]+[Path(__file__)]
    return dict(stamp(),**{p.name:sha(p) for p in sources})


def sequence(series,k):
    for _,pairs in plan(series,k):
        for i,j in pairs:yield "single",i,[j]
    if series=="Handle1":
        for start in (8,32):yield "still",k,list(range(start,start+8))
    if series=="Burst1":
        for i in range(k*3,k*3+3):
            yield "still",i,list(range(1,9))
            yield "transition",i,list(range(2,10))


def solve(kind,frames,geom):
    t=time.perf_counter()
    try:
        if kind=="single":
            f=frames[-1]
            geom.check(f)
            if m.describe(f)["dim"]:raise ValueError("dim")
            if not f["certificate"]["loc_ok"] or f["certificate"]["loc_error"]:raise ValueError("locator_error")
            result=pv.solve(m.planes(f),m.camera(geom))
        else:
            result=ps.solve(frames,geom)
        dashboard.encode(result)
        return dict(result,reason="qualified",ms=(time.perf_counter()-t)*1.e3)
    except m.NUMERIC as err:
        return dict(reason=str(err)[:92],ms=(time.perf_counter()-t)*1.e3)


def target(root,tag):
    require(tag.isalnum(),"new tag needed")
    return root/("precise_predictions_"+tag+".json")


def run(series,tag):
    require(pv.attach(),"build kernels")
    cv2.setNumThreads(1)
    pins=locked()
    root,geom,proof=acquire(series)
    dest=target(root,tag)
    require(not dest.exists(),"use a new tag")
    rows=[];inputs=[]
    for k in range(SIZE[series]):
        streams=intake(root,proof,k,series)
        inputs.append(versions(streams))
        cache={}
        for kind,i,indices in sequence(series,k):
            frames=[]
            for j in indices:
                if (i,j) not in cache:
                    cache[i,j]=restore(root/("group_%02d"%i),streams[i][0][j],geom)
                frames.append(cache[i,j])
            result=solve(kind,frames,geom)
            rows.append(dict(kind=kind,group=i,indices=indices,frames=list(map(m.identity,frames)),value=result))
    require(locked()==pins,"sources changed")
    print("sealed",series,store(dest,dict(development=True,physical=False,code=pins,inputs=inputs,rows=rows),True),
          flush=True)


def audit(kind,val,frames):
    if not val.get("box"):
        require(set(val)=={"ms","reason"} and val["reason"]!="qualified","partial result")
        return
    require(val["engine"]==pv.ENGINE and val["reason"]=="qualified" and
            not val["accuracy_verified"] and not val["inherited_dimensions"] and
            not val["box"]["accuracy_verified"],"unsupported claim")
    if kind=="single":
        require(pv.solid_valid(val["depth_proof"],val["solid"]) and
             pv.side_measure.exterior_ok(val["exterior"]) and pv.visibility.valid(val["visibility"]) and
             not pv.visibility.blocked(val["visibility"]) and val["stats"]["converged"] and
             min(val["stats"]["gains"])>0.,"missing support")
    else:
        require(ps.valid(val) and val["consensus"]["samples"]==frames,"wrong exposure")


def score(series,tag):
    from parcel_score import projected_target,inspect,check_id
    root,geom,proof=acquire(series)
    dest=target(root,tag)
    result=get(dest)
    require(result["code"]==locked() and result["development"] and not result["physical"],"drift")
    expected=[]
    for k in range(SIZE[series]):
        streams=intake(root,proof,k,series)
        require(result["inputs"][k]==versions(streams),"packet change")
        for kind,i,indices in sequence(series,k):
            expected.append((kind,i,indices,[streams[i][0][j] for j in indices]))
    out=[]
    for (kind,i,indices,refs),row in zip(expected,result["rows"],strict=True):
        require((kind,i,indices)==(row["kind"],row["group"],row["indices"]),"order")
        for f,r in zip(row["frames"],refs,strict=True):check_id(f,r)
        truth=projected_target(series,i,indices[-1],proof["camera"]) if kind!="transition" else None
        val=row["value"]
        audit(kind,val,row["frames"])
        metric=inspect(val,*truth) if truth else dict(returned=bool(val.get("box")),
                   reason=val["reason"],ms=val["ms"])
        out.append(dict(kind=kind,group=i,index=indices[-1],z=truth[1] if truth else 0,score=metric))
    report=summarize(out)
    print("scored",series,store(root/("precise_score_"+tag+".json"),dict(
        development=True,physical=False,inputs=sha(dest),rows=out,report=report),True),flush=True)


def summarize(rows):
    output={}
    for kind in ("single","still","transition"):
        sub=[r for r in rows if r["kind"]==kind]
        if not sub:continue
        report={}
        for z in (0,500,1000,2000,3000,"positive"):
            refs=[r["score"] for r in sub if (r["z"]==z if z!="positive" else r["z"])]
            if not refs:continue
            ok=[r for r in refs if r.get("returned")]
            counts=[len(refs),len(ok),sum(r.get("joint",False) for r in ok),
                    sum(r.get("joint",False) and r.get("volume_ok") for r in ok),
                    sum(r.get("max_pct",0.)>10 for r in ok)]
            report[str(z)]=dict(counts=counts,why=Counter(v["reason"] for v in refs),
                 time=np.percentile([r["ms"] for r in ok],[50,90,100]).round(1).tolist() if ok else [],
                 max_pct=np.percentile([r["max_pct"] for r in ok],[50,90,100]).round(4).tolist() if z and ok else [])
        print(kind,{k:v["counts"] for k,v in report.items()},flush=True)
        output[kind]=report
    return output


def summary(tag):
    from dev_pixels import WORK
    rows=[]
    for series in SIZE:
        root=WORK/("generated_"+series)
        values=get(root/("precise_score_"+tag+".json"))
        require(values["inputs"]==sha(target(root,tag)) and values["development"] and
                not values["physical"],"changed ledger")
        rows.extend(values["rows"])
    for key,v in summarize(rows).items():
        print(key,v.get("positive",v.get("0")))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("action",choices=("predict","score","summary"))
    p.add_argument("series",choices=(*SIZE,"all"))
    p.add_argument("tag")
    a=p.parse_args()
    if a.action=="summary":summary(a.tag)
    else:
        for s in SIZE if a.series=="all" else (a.series,):
            (run if a.action=="predict" else score)(s,a.tag)
