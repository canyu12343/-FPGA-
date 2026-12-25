"""Compare the independent exhaustive and demand-driven TRAIN replays.

Subsequent scoring consumes sealed outputs only. Fail closed if any pose,
raw raster, centroid weight, selected vertex or strict triangle was changed.
"""
from train_io import SIM, ROOT, OUT, Path, get, require, sha, stamp, store, np
from verify_guard import dep, pins, encode, compare
from topology_trial import archive, raw, identity
from guard_trial import signature as guarded
from location_score import summary
from collections import Counter
import sys,re

def check(name,verified):
    tag,folder,full=archive(name)
    require(re.fullmatch("verified_"+tag+r"_\d{8}_\d{6}_\d{6}",verified),"invalid replay identifier")
    path=SIM/(verified+".json")
    fast=get(path)
    n=160 if tag=="matrix" else 572
    require(fast["train_only"] and not fast["physical"] and fast["part"]==tag and not fast["errors"]
            and fast["sources"]==pins() and len(fast["rows"])==len(full)==n,"stale replay")
    t=folder/"topology"
    files=get(t/"index.json")
    geom=get(t/"scores.json")
    require(files["index"]==sha(folder/"index.json") and files["sources"]==identity(tag) and
            geom["source"]==sha(t/"index.json") and geom["tag"]==tag,"mismatched experiment")
    done=set()
    totals=Counter()
    for row in fast["rows"]:
        k=row["i"]
        a=full[k]
        require(k not in done and row["tag"]==tag and row["source"]==a["raw"] and
                not compare(row["model"],a["geometry"]["model"]),"mismatched pose or frame")
        done.add(k)
        arrays=raw(folder,a)
        v,w,good=[arrays[n] for n in ("v","w","strict")]
        require(row["points"]==len(v) and row["vertices"]==dep(v.tobytes()) and
                row["mask"]==dep(good.tobytes()) and row["strict"]==int(good.sum()) and
                row["weights"]==(dep(w.tobytes()) if len(w) else None),f"different evidence {k}")
        q=t/a["points"]
        require(sha(q)==files["files"][k],"mesh changed")
        with np.load(q,allow_pickle=False) as arr:
            tri=arr["strict"]
            require(len(tri)==row["faces"] and row["ply"]==dep(encode(v[good],tri)),f"wrong topology {k}")
        totals.update({n:row[n] for n in ("points","strict","faces")})
    require(len(done)==n and totals["faces"]==geom["summary"]["all"]["strict"]["triangles"],"population changed")
    print(tag,verified,n,totals,flush=True)
    return dict(reference=name,verified=verified,hashes=dict(index=sha(folder/"index.json"),
                verified=sha(path),topology=sha(t/"index.json"),scores=sha(t/"scores.json")),
                count=n,observations=len({r["raw"] for r in fast["rows"]}),totals=dict(totals),
                identical=True,geometry=geom["summary"])

def report(matrix,matrix_verified,vga,vga_verified):
    reports={key:check(a,b) for key,a,b in (("matrix",matrix,matrix_verified),("vga",vga,vga_verified))}
    v=SIM/"guarded_a.json"
    results=get(SIM/"guarded_scores.json")
    require(results["input"]==sha(v) and get(v)["sources"]==guarded(),"stale guarded solution")
    for tag,info in reports.items():
        fresh=get(SIM/f"refit_{tag}_scores.json")
        require(fresh["prediction"]==sha(SIM/f"refit_{tag}_a.json"),"wrong location source")
        if tag=="vga":
            legacy={r["i"]:r["previous"] for r in get(SIM/"position_c_scores.json")["data"]}
        else:
            from camera_eval import reference,location
            from bundle_score import truth
            initial=get(SIM/"modes_a.json")["entries"]
            legacy={}
            for k,z,group,m in truth("matrix"):
                _,_,_,ref,box=reference(m)
                legacy[k]=location(initial[k]["result"]["old"],ref,box)
        rows=[dict(r,previous=legacy[r["i"]]) for r in fresh["rows"]]
        metrics=results["data"][tag]
        info.update(location={},diagnostic=metrics["compare"],dimensions=metrics["summary"],
                    stages=dict(loc=sha(SIM/f"refit_{tag}_scores.json"),shape=sha(SIM/"guarded_scores.json")))
        for name in fresh["scores"]:
            if name=="all":block=rows
            elif name=="720p":block=[x for x in rows if x["z"]>=2000]
            elif name.isdigit():block=[x for x in rows if x["z"]==int(name)]
            else:block=[x for x in rows if x["key"][0]==name]
            scored=summary(block)
            require(scored["now"]==fresh["scores"][name]["now"],"changed location scores")
            info["location"][name]=scored
    return dict(code=sha(Path(__file__)),train_only=True,physical=False,results=reports)
if __name__=="__main__":
    if len(sys.argv)==3:check(*sys.argv[1:])
    else:
        data=report(*sys.argv[1:])
        p=OUT/f"geometry_{stamp()}.json"
        print(p,store(p,data))
