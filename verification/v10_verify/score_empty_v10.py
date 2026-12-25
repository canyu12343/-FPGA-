"""Score sealed fixed-rig predictions only. Rejects remain in the denominator."""
from desk_ledger_v10 import RIG,BLANK,sys,Path,ROOT,OUT,get,store,sha,np,require,re
sys.path.insert(0,str(Path(__file__).resolve().parent))
from bundle_score import truth,dist,dimensions
from silhouette_seed_v10 import geometry,unpack
from collections import Counter
from run_empty_v10 import inputs

PREV="rtl_geometry_20261221_152929_824587"
REF="67f8fa46d7dd85b8b74478e2cc71f0fafff7de2ff2e6a2ab1eb1ab847d3a97db"
PAIRS="9cea32f4aa1e725189ae15d2ad2df474e2c805cfccac76fe84d151b8c18b1d22"

def summarize(rows):
    summary=dict(n=len(rows))
    for k in ("previous","seed","new"):
        a=[r[k] for r in rows if r.get(k)]
        summary[k]=dict(n=len(a),ok=sum(s["good"] for s in a),over10=sum(s["max_pct"]>10. for s in a),
           abs_pct=dist(np.abs([s["err_pct"] for s in a])),max_pct=dist([s["max_pct"] for s in a]),
           center_mm=dist([s["center_mm"] for s in a if "center_mm" in s]))
    ok=lambda r,k:bool((r.get(k) or {}).get("good"))
    summary["gain"]=sum(ok(r,"new") and not ok(r,"previous") for r in rows)
    summary["loss"]=sum(ok(r,"previous") and not ok(r,"new") for r in rows)
    return summary

def evaluate(r,m,z,which):
    p=np.array(r["start"]["start"] if which=="seed" else r["fit"],float)
    center=geometry(p,unpack(r["start"]["table"]))[0]
    return dict(dimensions(p[3:],m,z),center_mm=float(np.linalg.norm(center-m["center"])))

def score(name,checksum):
    require(re.fullmatch(r"desk_trial_\d{8}_\d{6}_\d{6}",name),"run name")
    path=OUT/(name+".json")
    require(sha(path)==checksum,"unsealed predictions")
    data=get(path)
    require(data["code"]==inputs() and data["rig"]==RIG and data["train_only"] and not data["physical"]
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
            if r["ok"]:
                require(r["model"]["field_verified"] is False,"unverified")
                for w in ("seed","new"):rec[w]=evaluate(r["model"],m,z,w)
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
