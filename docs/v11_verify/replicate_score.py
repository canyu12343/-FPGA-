"""All 2,925 triples of the sealed, independent development roster.

Empty scenes and different-object combinations are included, with no
preselection of identity, distance, release or pose. Shared images mean
these are not 2,925 independent experiments.
"""
from itertools import combinations,permutations
from collections import Counter
from pathlib import Path
import argparse
import re
import development_bench as db
import review_history as seed
from dev_pixels import ROOT,np,sha,get,store,stamp,require
from geometry_v11.quality import replicate as rep
from geometry_v11 import measure
from studio_archive import station


def version():
    return {p.relative_to(ROOT).as_posix():sha(p) for p in (Path(rep.__file__),
        Path(__file__),Path(seed.__file__),Path(db.__file__),Path(measure.__file__))}


def test():
    items=[]
    for i,angle in enumerate([.05,.22,.65]):
        items.append(rep.Measurement((210.+2*i,103.-i,160.-i),tuple(np.array([np.sin(angle),np.cos(angle),0.])),700.))
    for p in permutations(items):
        s=rep.compare(p)
        require(s["ok"] and s["median_mm"]==[212.,102.,159.] and
            "dims" not in s and "xyz" not in s,"order invariance")
    hits=[items[0]]*3
    require(not rep.compare(hits)["ok"],"unchanged view")
    bad=rep.Measurement((255.,101.,161.),items[0].facing,600.)
    s=rep.compare([bad,items[1],items[2]])
    require(not s["ok"] and "median_mm" not in s,"different object")
    try:rep.compare(items[:2])
    except measure.NUMERIC:pass
    else:raise AssertionError("fewer than three")
    print("PASS triplet geometry and suppression",flush=True)


def predict():
    v=version()
    fit=db.path(seed.FIT)
    require(sha(fit)==seed.DIGEST,"sealed prediction")
    data=get(fit)
    require(data["development_only"] and not data["blind_opened"] and
            not data["accuracy_verified"] and len(data["rows"])==27,"inputs")
    series={}
    _,cam,_,_=station()
    for k,r in data["rows"].items():
        model=r["review"]
        if "dims" in model:
            db.check(model,cam)
            series[k]=rep.Measurement.read(model,cam)
    samples=[]
    for keys in combinations(sorted(data["rows"]),3):
        if not all(k in series for k in keys):
            samples.append(dict(keys=keys,reason="missing_model",ok=False))
            continue
        selected=[series[k] for k in keys]
        a=rep.compare(selected)
        samples.append(dict(keys=keys,**a))
    require(len(samples)==2925 and v==version(),"incomplete")
    f=db.path("triple_fit_"+stamp()+".json")
    d=store(f,dict(versions=v,base=seed.DIGEST,items=samples,development_only=True,
                   accuracy_verified=False,blind_opened=False))
    store(f.with_suffix(".seal.json"),dict(sha256=d))
    print(f.name,d,len(series))
    return f.name


def score(filename):
    from joint_score import sealed,lab
    require(re.fullmatch(r"triple_fit_\d{8}_\d{6}_\d{6}\.json",filename),"name")
    f=db.path(filename)
    require(get(f.with_suffix(".seal.json"))==dict(sha256=sha(f)),"score seal")
    result=get(f)
    require(result["versions"]==version() and result["base"]==seed.DIGEST and
            result["development_only"] and not result["blind_opened"] and
            not result["accuracy_verified"],"inputs")
    pred=db.path(seed.FIT)
    require(sha(pred)==seed.DIGEST,"changed record")
    observations=get(pred)["rows"]
    initial,early,table,sizes,empty,origin=sealed(db.JOINT_PRED)
    require(all(k in initial and a["sensor_sha256"]==initial[k]["sensor_sha256"]
                for k,a in observations.items()),"changed input")
    def obj(k):return early[k]["key"][1] if k in early else table[k]["box_id"]
    def truth(k):
        if k in early:return np.asarray(sizes[obj(k)])
        return np.asarray(lab.score_item(table[k],initial[k]["unassisted"])["truth"][:3])
    tally={k:Counter() for k in ("same","other","empty")}
    scores=[]
    for keys,item in zip(combinations(sorted(initial),3),result["items"],strict=True):
        require(list(keys)==item["keys"],"order")
        kind="empty" if set(keys)&set(empty) else "same" if len(set(map(obj,keys)))==1 else "other"
        tally[kind][item["reason"] or "accepted"]+=1
        if not item["ok"] or kind!="same":continue
        actual=truth(keys[0])
        require(all(np.allclose(truth(k),actual) for k in keys),"inconsistent repeat reference")
        a=np.stack([observations[k]["review"]["dims"] for k in keys])
        b=np.array(item["median_mm"])
        require(np.allclose(b,np.median(a,axis=0)),"nonmedian output")
        def error(q):
            r=q/actual
            return abs(np.r_[r,np.prod(r)]-1.)*100.
        scores.append(dict(single=[error(v) for v in a],average=error(a.mean(0)),triplet=error(b),
                           obj=obj(keys[0]),views=keys))
    summary={k:dict(x) for k,x in tally.items()}
    print("counts",summary)
    stats={}
    counts=Counter(x["obj"] for x in scores)
    for key in ("single","average","triplet"):
        if not scores:continue
        e=np.stack([x[key] for x in scores]).reshape(-1,4)
        median,p90=np.percentile(e,[50,90],axis=0)
        below=[int((e[:,:3].max(1)<q).sum()) for q in (1.,2.,3.)]
        stats[key]=dict(n=len(e),median=median.tolist(),p90=p90.tolist(),below=below)
        print(key,len(e),np.round(median,2),np.round(p90,2),below)
    weight=sorted(counts.values(),reverse=True)
    print("repeat counts for distinct objects",weight,"bursts",len({t for x in scores for t in x["views"]}))
    out=db.path("triple_results_"+stamp()+".json")
    print(out.name,store(out,dict(details=summary,statistics=stats,object_counts=weight,source=origin,
                                 digest=sha(f),development_only=True,accuracy_verified=False,blind_opened=False)))
    require(scores and not tally["empty"]["accepted"] and not tally["other"]["accepted"],
            "identity or empty controls")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--self-test",action="store_true")
    p.add_argument("--score")
    a=p.parse_args()
    test()
    if not a.self_test:score(a.score or predict())
