"""Per-branch statistics for engineering diagnostics; no per-scene oracle selection."""
from train_io import Path,SIM,get,store,sha,require,np
from bundle_trial import deps
from paired_modes import PACK,roster
from score_modes import ground
from score import refs,dimensions,dist
from patch_radiance_v10 import geometry,unpack
import sys

def truth(tag):
    if tag=="matrix":
        p=get(PACK/"design.json")["training"]
        for record in roster():
            m=ground(p[record["index"]])
            yield record["file"],m["z"],[record["group"],record["group"],record["index"]],m
    elif tag=="vga":
        for k,z,key,obj in refs():yield k,z,key,obj[0] if obj else None
    else:raise ValueError("unexpected source")
def predictions(tag):
    path=SIM/f"bundle_{tag}_a.json"
    a=get(path)
    require(a["mode"]==tag and a["sources"]==deps() and a["train_only"] and not a["physical"],"changed solver")
    return a["data"]
def evaluate(tag):
    dataset=predictions(tag)
    rows=[]
    methods=("entry","tiles","profile","joint","border")
    for k,z,key,m in truth(tag):
        scores={}
        rows.append(dict(i=k,z=z,key=key,box=bool(m),methods=scores))
        if not m:continue
        for which,record in dataset[k].items():
            s=record["seed"]
            t=record["result"]
            for name in methods:
                obs=t.get(name,{})
                if "q" not in obs:continue
                q=np.array(obs["q"])
                geo=geometry(q,unpack(s["table"]))[0]
                scores[which+"_"+name]=dict(dimensions(q[3:],m,z),center_mm=float(np.linalg.norm(geo-m["center"])),
                       position_test=bool(obs.get("proof",{}).get("distributed")),registered=len(t.get("observations",[])))
    require(len(rows)==len(dataset),"missed prediction")
    all_stats={}
    for group in ("total","textured","plain","far",500,1000,2000,3000):
        def take(row):
            if not row["box"]:return False
            if group=="total":return True
            if group=="far":return row["z"]>=2000
            if group=="textured":return row["key"][1] in ("near_vga","parcel","carton")
            if group=="plain":return row["key"][1] in ("plain","white","far_vga")
            return row["z"]==group
        subset=[r["methods"] for r in rows if take(r)]
        t={}
        for which in ("edges","surface"):
            for method in methods:
                k=which+"_"+method
                scores=[r[k] for r in subset if k in r]
                joint=[r for r in subset if all(which+"_"+tag in r for tag in methods)]
                common=[r[k] for r in joint]
                t[k]=dict(n=len(subset),estimates=len(scores),ok=sum(x["good"] for x in scores),
                          common=len(common),common_ok=sum(x["good"] for x in common),
                          common_err=dist([x["max_pct"] for x in common]),estimated=dist([x["max_pct"] for x in scores]),
                          abs_pct=dist(np.abs([x["err_pct"] for x in scores])),
                          strict_support=sum(x["position_test"] for x in scores))
            print(tag,group,which,len(subset),*[(t[which+"_"+m]["ok"],t[which+"_"+m]["estimates"],
                  t[which+"_"+m]["common_ok"]) for m in methods],t[which+"_profile"]["common"])
        all_stats[str(group)]=t
    return dict(train_only=True,physical=False,source=sha(SIM/f"bundle_{tag}_a.json"),scorer=sha(Path(__file__)),
                summary=all_stats,rows=rows)
if __name__=="__main__":
    for tag in sys.argv[1:]:
        require(tag in ("matrix","vga"),"no source")
        print(store(SIM/f"bundle_{tag}_scores.json",evaluate(tag),True))
