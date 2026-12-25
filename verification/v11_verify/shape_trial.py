"""All unordered triples of the approved development bursts, with sealed predictions."""
from itertools import combinations
from pathlib import Path
from collections import Counter
import argparse,re
from dev_pixels import ROOT,np,sha,stamp,store,require,get
import development_bench as db
import review_history as seed
import floor_probe
import shape_profile as sp
import cross_score as trials


def versions():
    src=[Path(k.__file__) for k in (seed,sp,sp.replicate,sp.slabs,trials,sp.pg,
         sp.pg.lines,sp.slabs.bundle,sp.slabs.silhouette,sp.native,sp.measure,sp.field_corner)]
    return db.versions([Path(__file__),*src,*floor_probe.sources(),
                        sp.native.SOURCE,sp.native.SO,sp.native.TAG])


def predict():
    require(sp.native.connect(),"native kernels unavailable")
    path=db.path(seed.FIT)
    require(sha(path)==seed.DIGEST,"reference changed")
    frozen=get(path)
    require(frozen["development_only"] and not frozen["blind_opened"] and
        not frozen["accuracy_verified"] and len(frozen["rows"])==27,"scope")
    v=versions()
    rows={}
    for key,frames,cam,_,prior in floor_probe.inputs():
        stored=frozen["rows"][key]
        require(stored["sensor_sha256"]==prior["sensor_sha256"] and key not in rows,"burst digest")
        model=stored["review"]
        if "dims" not in model:continue
        db.check(model,cam)
        rows[key]=sp.describe(frames,cam,model,prior["floor"])
    require(len(rows)==19,"wrong static model denominator")
    print("identified directions",Counter(x[1].measured().shape[1] if x[1] is not None
          else 0 for x in rows.values()),flush=True)
    combos=[]
    for keys in combinations(sorted(frozen["rows"]),3):
        item=dict(reason="incomplete")
        if all(k in rows for k in keys):item=sp.variants([rows[k] for k in keys])
        combos.append(dict(keys=keys,**item))
    require(len(combos)==2925 and v==versions(),"comparison scope")
    report=db.path("shape_summary_"+stamp()+".json")
    digest=store(report,dict(development_only=True,blind_opened=False,accuracy_verified=False,
        source=v,input=seed.DIGEST,rows=combos,quality={k:why for k,(_,_,why) in rows.items()},
        observed_rank={k:p.measured().shape[1] if p is not None else 0 for k,(_,p,_) in rows.items()}))
    store(report.with_suffix(".seal.json"),dict(sha256=digest))
    print(report.name,digest,Counter(note for _,_,note in rows.values()),flush=True)
    return report.name


def aggregate(scores):
    return {name:trials.summarize([s[name] for _,s in scores if name in s])
            for name in sp.MODES if any(name in s for _,s in scores)}


def score(name):
    from joint_score import sealed,lab
    require(re.fullmatch(r"shape_summary_\d{8}_\d{6}_\d{6}\.json",name),"wrong observation name")
    target=db.path(name)
    h=sha(target)
    require(get(target.with_suffix(".seal.json"))==dict(sha256=h),"seal mismatch")
    results=get(target)
    require(results["source"]==versions() and results["input"]==seed.DIGEST and
            results["development_only"] and not results["accuracy_verified"] and
            not results["blind_opened"],"source or scope changed")
    initial,early,table,sizes,empty,source=sealed(db.JOINT_PRED)
    def label(k):return early[k]["key"][1] if k in early else table[k]["box_id"]
    def truth(k):
        if k in early:return np.array(sizes[label(k)])
        return np.array(lab.score_item(table[k],initial[k]["unassisted"])["truth"][:3])
    counts={k:Counter() for k in ("empty","same","mixed")}
    scores=[]
    for key,row in zip(combinations(sorted(initial),3),results["rows"],strict=True):
        require(list(key)==row["keys"],"changed observation order")
        group="empty" if set(key)&set(empty) else "same" if len(set(map(label,key)))==1 else "mixed"
        counts[group][row.get("reason","accepted")]+=1
        if "predictions" not in row or group!="same":continue
        actual=truth(key[0])
        require(all(np.allclose(actual,truth(k)) for k in key),"inconsistent labels")
        item={}
        for method,dims in row["predictions"].items():
            rel=np.asarray(dims)/actual
            item[method]=(100.*abs(np.r_[rel,rel.prod()]-1.)).tolist()
        scores.append((label(key[0]),item))
    common=[s for s in scores if len(s[1])==len(sp.MODES)]
    groups=dict(overall=aggregate(scores),shared=aggregate(common))
    items={t:aggregate([s for s in common if s[0]==t]) for t in sorted(set(s[0] for s in common))}
    print("comparisons",counts,"common",len(common),"objects",len(items))
    for method,values in groups["shared"].items():
        print(method,values["sides"],values["joint"],"med",np.round(values["median"],2),
              "p90",np.round(values["p90"],2))
    out=db.path("shape_benchmark_"+stamp()+".json")
    print(out.name,store(out,dict(algorithm=h,source=source,counts=counts,groups=groups,items=items,
          development_only=True,blind_opened=False,accuracy_verified=False)))
    require(not counts["empty"]["accepted"] and not counts["mixed"]["accepted"] and len(scores)==34
            and len(common)>0,"failed controls")


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--score")
    args=cli.parse_args()
    require(sp.native.connect(),"native kernels unavailable")
    score(args.score or predict())
