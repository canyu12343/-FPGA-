"""Same inputs, diagnose correlated radiance against the earlier independent fit."""
from patch_trial import items,links
from train_io import SIM,ROOT,Path,sha,store,get,INPUT_SHA,require,np
from score import refs,dimensions,dist
from band_outline_trial import read
from cuboid_review_v10 import diffuse
from silhouette_seed_v10 import geometry,unpack
import sys

def compare(tag):
    file=SIM/f"patch_{tag}_a.json"
    pred=get(file)
    require(pred["sources"]==links() and pred["inputs"]==INPUT_SHA and pred["mode"]==tag,"stale")
    if tag=="new":
        prev={k:{"dense":dict(q=a["poses"]["profile"],stats=a["profile_fit"])} if
              "profile" in a.get("poses",{}) else {} for k,a in read().items()}
    else:prev=get(SIM/"radiance_a.json")["data"]
    seeds=dict(items(tag))
    out={}
    for k,z,key,obj in refs():
        v={}
        out[k]=dict(i=k,key=key,z=z,positive=bool(obj),scores=v)
        if not obj:continue
        for name,s in seeds[k].items():
            result={}
            for lab,src in (("original",prev),("patch",pred["data"])):
                p=src[k].get(name,{})
                if "q" not in p:continue
                q=np.array(p["q"])
                ctr=geometry(q,unpack(s["table"]))[0]
                result[lab]=dict(dimensions(q[3:],obj[0],z),diffuse=diffuse(p["stats"]),
                              center_mm=float(np.linalg.norm(ctr-obj[0]["center"])))
            v[name]=result
    stats={}
    for name in (["dense"] if tag=="new" else ["observed","outline"]):
        for grp in ("all","diffuse","pattern",500,1000,2000,3000):
            def subset(v):
                if isinstance(grp,int):return v["z"]==grp
                if grp=="all":return True
                return v["scores"][name].get("original",{}).get("diffuse")==(grp=="diffuse")
            rows=[r["scores"][name] for r in out.values() if name in r["scores"] and subset(r)]
            s={}
            for key in ("original","patch"):
                common=[x[key] for x in rows if len(x)==2]
                all_rows=[x[key] for x in rows if key in x]
                s[key]=dict(available=len(all_rows),raw_ok=sum(x["good"] for x in all_rows),
                       common=len(common),ok=sum(x["good"] for x in common),
                       max_pct=dist([x["max_pct"] for x in common]),center_mm=dist([x["center_mm"] for x in common]))
            print(name,grp,*[(q["raw_ok"],q["available"],q["ok"],q["common"],q["max_pct"]) for q in s.values()])
            stats[f"{name}_{grp}"]=s
    return dict(source=sha(file),train_only=True,physical=False,scorer=sha(Path(__file__)),
                summary=stats,rows=out)

if __name__=="__main__":
    for k in sys.argv[1:]:
        require(k in ("new","original"),"wrong source")
        print(store(SIM/f"patch_{k}_scores.json",compare(k),True))
