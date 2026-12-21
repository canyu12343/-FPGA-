"""Score independently sealed TRAIN predictions. No candidate selection."""
from preview_comparison import stats, Path,sha,require,re,get,SIM,OUT,store,stamp,sys,truth,reference,location
from paired_location import arms,pins
from collections import Counter

def score(name,tag,methods,source,label):
    require(re.fullmatch(label+f"_{tag}"+r"_\d{8}_\d{6}_\d{6}",name),"bad prediction path")
    f=SIM/(name+".json")
    pred=get(f)
    require(pred["source"]==source() and pred["train_only"] and not pred["physical"] and
            tag==pred["tag"] and pred["arms"]==list(methods),"unbound experiment")
    rows=[]
    for r,(k,z,key,m) in zip(pred["rows"],truth(tag),strict=True):
        require(k==r["i"],"inconsistent manifest")
        if m:ref,box=reference(m)[-2:]
        def evaluate(a):
            return location(a,ref,box) if m else dict(found=a["found"])
        item=dict(i=k,z=z,key=key,positive=bool(m),previous=evaluate(r["initial"]),initial_ms=r["initial_ms"])
        for which in methods:
            a=r[which]
            p=a["location"]
            route=p["route"]
            if route=="resampled":route="surface" if "depth" in p["model"] else "outline"
            row=dict(found=p["found"],reason=p.get("reason",route),**p.get("position",{}))
            item[which]=dict(score=evaluate(row),route=route,reason=row["reason"],ms=a["ms"],total_ms=a["total_ms"])
        rows.append(item)
    groups={"all":rows}
    for k in (500,1000,2000,3000):groups[str(k)]=[r for r in rows if r["z"]==k]
    if tag=="matrix":groups["720p"]=[r for r in rows if r["z"]>=2000]
    for k in sorted(set(r["key"][0] for r in rows)):groups[k]=[r for r in rows if r["key"][0]==k]
    output={}
    for key,t in groups.items():
        arms={name:stats(t,name) for name in methods}
        output[key]=arms
        print(tag,key,len(t),[(a,v["now"]["within10"],*v["now"]["xyz_mm"][:2],v["gain"],v["loss"],
              v["paired"]["worse10"],v["cost_ms"][0][-1]) for a,v in arms.items()])
    return dict(input=name,sha256=sha(f),rows=rows,summary=output)
def run(names,methods,source,label):
    merged={tag:score(f,tag,methods,source,label) for tag,f in zip(("vga","matrix"),names,strict=True)}
    f=OUT/f"{label}_{stamp()}.json"
    print(f,store(f,dict(scorer=sha(Path(__file__)),train_only=True,physical=False,results=merged)))
if __name__=="__main__":run(sys.argv[1:],arms(),pins,"sparse")
