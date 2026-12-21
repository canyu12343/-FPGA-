"""Use the unchanged metric with a new, SHA-sealed engineering trial.
Earlier predictions and their scores remain immutable. Source hashes identify
the exact version used at prediction time. No running estimator is invoked.
"""
from score_empty_v10 import (OUT,Path,require,get,sha,sys,store,re,np,truth,summarize,evaluate,dist,
                         Counter,RIG,PAIRS,BLANK,REF,PREV)

def score(name,checksum):
    require(re.fullmatch(r"desk_(?:envelope|texture|pairs|profile|joint|volume|bundle|static|render)_\d{8}_\d{6}_\d{6}",name),"run name")
    path=OUT/(name+".json")
    require(sha(path)==checksum,"unsealed predictions")
    data=get(path)
    require(data["rig"]==RIG and data["train_only"] and not data["physical"]
            and data["reference"]==BLANK[data["empty"]] and len(data["rows"])==80,"wrong profile")
    ref=OUT/(PREV+".json")
    q=OUT/(RIG+".json")
    require(sha(ref)==REF and sha(q)==PAIRS,"prior measurements")
    prior=get(ref)["rows"]
    pairs=get(q)["samples"]
    pure=data["mode"]=="wrong"
    info={} if pure else {k:(z,group,m) for k,z,group,m in truth("matrix") if z>=2000}
    rows=[]
    for j,(r,t) in enumerate(zip(data["rows"],prior)):
        require(r["seq"]==t["seq"]==j+1 and r["key"]==t["i"] and pairs[j]["sha"]==r["source"],"sequence")
        rec=dict(i=r["key"],z=t["z"],material=t["material"],ok=r["ok"],ms=r["ms"])
        if not r["ok"]:rec["error"]=r["reason"]
        if not pure:
            z,g,m=info[r["key"]]
            require(z==t["z"] and g[0]==t["material"],"cad key")
            rec["previous"]=t["rtl"].get("reviewed")
            if "model" in r:
                require(r["model"]["field_verified"] is False,"model status")
                rec["seed"]=evaluate(r["model"],m,z,"seed")
            if r["ok"]:
                require(r["model"]["field_verified"] is False,"unverified")
                rec["new"]=evaluate(r["model"],m,z,"new")
        rows.append(rec)
    require(len(rows)==80 and (pure or len(set(info))==80),"wrong denominator")
    groups={} if pure else {k:summarize([r for r in rows if k in ("all",str(r["z"]),r["material"])])
                            for k in ("all","2000","3000","carton","white")}
    return dict(train_only=True,physical=False,name=name,predictions=checksum,scorer=sha(Path(__file__)),
            stats=groups,mode=data["mode"],background=data["empty"],previous=REF,rig=PAIRS,
            counts=Counter(r.get("error","fit") for r in rows),ms=dist([r["ms"] for r in rows]),rows=rows)

if __name__=="__main__":
    a=score(*sys.argv[1:])
    p=OUT/(a["name"]+"_summary.json")
    digest=store(p,a,True)
    print(p.stem,digest)
    print(a["counts"],a["ms"])
    for n,g in a["stats"].items():
        print(n,"previous",g["previous"]["ok"],"seed",g["seed"]["ok"],"new",g["new"]["ok"],
              "loss",g["loss"],">10",g["new"]["over10"],g["new"]["max_pct"])
