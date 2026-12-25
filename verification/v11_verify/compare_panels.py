"""Isolated support-independent route. Predictions first. Scores in a separate invocation."""
from dev_pixels import (Path,ROOT,stamp_sources,observations,INPUT_SHA,cam_ok,cv2,np,
                        WORK,store,sha,get,time,require,sys)
import argparse


def sources():
    files=[Path(__file__),*(ROOT/"software/host_pc/geometry_v11").glob("*.py")]
    return {**stamp_sources(),**{p.relative_to(ROOT).as_posix():sha(p) for p in files}}


def predict(target):
    from geometry_v11 import panels
    from geometry_v10 import q6_regions
    stamp=sources()
    dst=target/"predicted.json"
    require(not dst.exists(),"already exists")
    vals=[]
    t0=time.perf_counter()
    for i,key,cam,data in observations("vga"):
        cam_ok(data,cam)
        cv2.setRNGSeed(472)
        np.random.seed(472)
        start=time.perf_counter()
        v=panels.evaluate(data,cam)
        unit=dict(group="vga",i=i,camera=cam,source=key,reason=v["reason"],
                  ms=(time.perf_counter()-start)*1000,
                  panel=bool(v.get("panel",{}).get("supported")),side=len(v.get("sides",())))
        if v.get("box"):
            b=v["box"]
            unit.update(dims=b["dims"],center=b["xyz"],roi=v["surface"]["roi"])
        vals.append(unit)
        if not i%50:print("frames",i+1,"elapsed",round(time.perf_counter()-t0,2),flush=True)
    require(sources()==stamp and len(vals)==572,"source or sample drift")
    print("PREDICTIONS",store(dst,dict(rows=vals,versions=stamp,train_only=True,physical=False,
                                          classifier=q6_regions.version(),vga=INPUT_SHA)))


def score(target):
    from contest_score import metric,summarize
    from evaluation_reference import read,REF
    f=target/"predicted.json"
    pred=get(f)
    require(pred["train_only"] and not pred["physical"] and pred["vga"]==INPUT_SHA,"wrong scope")
    table={x["i"]:x for x in read() if x["group"]=="vga"}
    require(len(table)==572 and [x["i"] for x in pred["rows"]]==list(range(572)),"coverage")
    rows=[metric(x,table[x["i"]]) for x in pred["rows"]]
    summary=summarize(rows)
    for present,label in [(True,"positive"),(False,"negative")]:
        group=[a for a in pred["rows"] if table[a["i"]]["has"]==present]
        print(label,len(group),"panels",sum(a["panel"] for a in group),
              "2 surfaces",sum(a["side"]>0 for a in group),"targets",sum("dims" in a for a in group))
    print("STATS",summary["all"])
    print("SCORING",store(target/"score.json",dict(summary=summary,pred=sha(f),truth=sha(REF)),True))


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("mode",choices=("predict","score"))
    ap.add_argument("tag")
    a=ap.parse_args()
    require(a.tag.isalnum(),"run ID")
    (predict if a.mode=="predict" else score)(WORK/a.tag)
