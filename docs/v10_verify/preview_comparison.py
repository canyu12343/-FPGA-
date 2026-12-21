"""Read scored rows only after paired inference has closed both TRAIN groups."""
from preview_benchmark import require, get, SIM, Path, signature, sha, np, store, stamp
from train_io import OUT
from location_score import summary
from bundle_score import truth
from camera_eval import reference,location
from collections import Counter
import re,sys

def stats(rows,name):
    sub=[dict(r,now=r[name]["score"],route=r[name]["route"]) for r in rows]
    times=np.array([[r["initial_ms"],r[name]["ms"],r[name]["total_ms"]] for r in rows])
    a=summary(sub)
    a.update(cost_ms=np.percentile(times,[50,90,99],axis=0).round(3).tolist(),
             reasons=dict(Counter(r[name]["reason"] for r in rows)))
    return a

def score(path,tag):
    require(re.fullmatch(f"local_{tag}"+r"_\d{8}_\d{6}_\d{6}",path),"bad path")
    f=SIM/(path+".json")
    d=get(f)
    require(d["source"]==signature() and d["tag"]==tag and d["train_only"] and not d["physical"],"unbound pair")
    rows=[]
    for r,(k,z,keys,model) in zip(d["rows"],truth(tag),strict=True):
        require(k==r["i"],"changed order")
        if model:ref,box=reference(model)[-2:]
        def evaluate(p):
            return location(p,ref,box) if model else dict(found=p["found"])
        item=dict(i=k,z=z,key=keys,positive=bool(model),initial_ms=r["initial_ms"],previous=evaluate(r["initial"]))
        for which in ("local","full"):
            a=r[which]
            p=a["location"]
            row=dict(found=p["found"],reason=p.get("reason","refined"),**p.get("position",{}))
            item[which]=dict(score=evaluate(row),route=p["route"],reason=row["reason"],ms=a["ms"],total_ms=a["total_ms"])
        rows.append(item)
    groups={"all":rows}
    for k in (500,1000,2000,3000):groups[str(k)]=[r for r in rows if r["z"]==k]
    if tag=="vga":groups["wire"]=[r for r in rows if r["key"][0]=="wire"]
    else:groups["720p"]=[r for r in rows if r["z"]>=2000]
    output={}
    for key,block in groups.items():
        pair={k:stats(block,k) for k in ("local","full")}
        output[key]=pair
        print(tag,key,len(block),[(k,d["now"]["within10"],d["now"]["xyz_mm"][:2],d["gain"],d["loss"],
              d["paired"]["worse10"],d["cost_ms"][0][-1]) for k,d in pair.items()])
    return dict(input=path,sha256=sha(f),rows=rows,summary=output)

if __name__=="__main__":
    result={tag:score(name,tag) for tag,name in zip(("vga","matrix"),sys.argv[1:],strict=True)}
    path=OUT/f"paired_preview_{stamp()}.json"
    print(path,store(path,dict(train_only=True,physical=False,results=result,scorer=sha(Path(__file__)))))
