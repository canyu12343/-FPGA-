"""Paired numerical comparison for all capture triples, including all blanks.

Infer the common dimensions before opening any labels. A repeated source may
belong to many triples. Only paired differences have a sensible interpretation.
"""
from itertools import combinations,permutations
from pathlib import Path
from collections import Counter
import argparse,re
import development_bench as db
from dev_pixels import np,require,sha,store,get,stamp,ROOT
from geometry_v11.quality import replicate as rep,projection_series as joint
from geometry_v11 import measure
import review_history as seed
from studio_archive import station

VARIANTS=("projection","sensitivity","horizontal","tangent")
ALL=("median","average")+VARIANTS


def variants(visits,cam):
    info=rep.compare(visits)
    if not info["ok"]:return dict(reason=info["reason"])
    answer=dict(median=info["median_mm"],average=np.mean([v.spans for v in visits],0).tolist())
    for method in VARIANTS:
        try:
            answer[method]=joint.combine(visits,cam,method).tolist()
        except measure.NUMERIC as exc:
            answer[method]=dict(reason=str(exc)[:76])
    return dict(predictions=answer)


def tests():
    cam=dict(fx=602.,baseline_mm=30.)
    size=(254.,128.,106.)
    visits=[]
    for a,r in zip([.12,.74,1.34],[798.,910.,1750.],strict=True):
        bearing=np.array([np.sin(a),np.cos(a),.18])
        visits.append(rep.Measurement(size,tuple(bearing/np.linalg.norm(bearing)),r))
    for p in permutations(visits):
        trial=variants(p,cam)["predictions"]
        require(all(np.allclose(trial[v],size) for v in ALL),"exact shape")
    require("reason" in variants([visits[0]]*3,cam),"same viewpoint")
    invalid=rep.Measurement((290.,128.,106.),visits[-1].facing,900.)
    require("reason" in variants(visits[:2]+[invalid],cam),"changed parcel")
    print("PASS size, permutations, similar views and mixed items")


def versions():
    return {p.relative_to(ROOT).as_posix():sha(p) for p in
            [Path(obj.__file__) for obj in (rep,joint,db,seed,measure)]+[Path(__file__)]}


def predict():
    path=db.path(seed.FIT)
    require(sha(path)==seed.DIGEST,"wrong reference")
    data=get(path)
    require(data["development_only"] and not data["accuracy_verified"] and
            not data["blind_opened"] and len(data["rows"])==27,"development boundary")
    _,cam,_,_=station()
    models={}
    before=versions()
    for k,item in data["rows"].items():
        box=item["review"]
        if "dims" not in box:continue
        db.check(box,cam)
        models[k]=rep.Measurement.read(box,cam)
    output=[]
    for keys in combinations(sorted(data["rows"]),3):
        r=dict(reason="incomplete")
        if all(k in models for k in keys):
            r=variants([models[k] for k in keys],cam)
        output.append(dict(keys=keys,**r))
    require(len(output)==2925 and before==versions(),"roster or version")
    path=db.path("projections_fit_"+stamp()+".json")
    digest=store(path,dict(development_only=True,accuracy_verified=False,blind_opened=False,
                           source=before,input=seed.DIGEST,rows=output))
    store(path.with_suffix(".seal.json"),dict(sha256=digest))
    print(path.name,digest,flush=True)
    return path.name


def summarize(errors):
    a=np.array(errors)
    med,p90=np.percentile(a,[50,90],axis=0)
    return dict(n=len(a),median=med.tolist(),p90=p90.tolist(),
                sides=[int((a[:,:3].max(1)<t).sum()) for t in (1.,2.,3.)],
                joint=[int((a.max(1)<t).sum()) for t in (1.,2.,3.)])


def score(filename):
    from joint_score import sealed,lab
    require(re.fullmatch(r"projections_fit_\d{8}_\d{6}_\d{6}\.json",filename),"identifier")
    file=db.path(filename)
    digest=sha(file)
    require(get(file.with_suffix(".seal.json"))==dict(sha256=digest),"seal")
    data=get(file)
    require(data["source"]==versions() and data["input"]==seed.DIGEST and
            data["development_only"] and not data["accuracy_verified"] and
            not data["blind_opened"],"versions")
    ref=db.path(seed.FIT)
    require(sha(ref)==seed.DIGEST,"changed initial estimates")
    base=get(ref)["rows"]
    initial,early,table,sizes,empty,source=sealed(db.JOINT_PRED)
    require(set(base)==set(initial) and all(
        r["sensor_sha256"]==initial[k]["sensor_sha256"] for k,r in base.items()),"sensor inputs")
    def label(k):return early[k]["key"][1] if k in early else table[k]["box_id"]
    def truth(k):
        if k in early:return np.array(sizes[label(k)])
        return np.array(lab.score_item(table[k],initial[k]["unassisted"])["truth"][:3])
    counts={k:Counter() for k in ("empty","same","mixed")}
    scores=[]
    for key,row in zip(combinations(sorted(initial),3),data["rows"],strict=True):
        require(list(key)==row["keys"],"order")
        group="empty" if set(key)&set(empty) else "same" if len(set(map(label,key)))==1 else "mixed"
        counts[group][row.get("reason","accepted")]+=1
        if "predictions" not in row or group!="same":continue
        actual=truth(key[0])
        require(all(np.allclose(actual,truth(k)) for k in key),"changed label")
        r={}
        for route in ALL:
            answer=row["predictions"][route]
            if isinstance(answer,dict):continue
            ratio=np.array(answer)/actual
            r[route]=(100.*abs(np.r_[ratio,ratio.prod()]-1.)).tolist()
        scores.append((label(key[0]),r))
    print(counts,len(scores),"distinct items",len(set(x for x,_ in scores)))
    results={}
    for route in ALL:
        stats=summarize([s[route] for _,s in scores if route in s])
        print(route,stats["n"],stats["sides"],stats["joint"],
              np.round(stats["median"],2),np.round(stats["p90"],2))
        results[route]=stats
    target=db.path("projections_scores_"+stamp()+".json")
    print(target.name,store(target,dict(development_only=True,blind_opened=False,
          accuracy_verified=False,source=source,input=digest,
          counts={k:dict(v) for k,v in counts.items()},summary=results)))
    require(not counts["empty"]["accepted"] and not counts["mixed"]["accepted"] and scores,
            "negative controls")


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--score")
    cli.add_argument("--test",action="store_true")
    args=cli.parse_args()
    tests()
    if not args.test:score(args.score or predict())
