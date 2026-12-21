"""Keep raw hint, independently validated observation and full review separate."""
from tile_dataset import SIM,OUT,require,sha,get,Path,build,signature,sys,store
from bundle_score import truth,dist
from camera_eval import reference,location
from collections import Counter

def score(f):
    rec=get(f)
    tag=rec["tag"]
    data=rec["rows"]
    require(rec["sources"]==signature() and rec["train_only"] and not rec["physical"],"stale trial")
    for name,sig in rec["builds"].items():require(build(name)[1]==sig,"stale model")
    rows=[]
    for key,z,group,m in truth("vga" if tag=="vga" else "matrix"):
        if tag not in ("vga","matrix") and z<2000:continue
        r=data[key]
        core=r["core"]
        hit=r["confirmed"]
        if m:ref,bbox=reference(m)[-2:]
        def loc(p):return location(p,ref,bbox) if m else dict(found=p["found"])
        hints=[loc(dict(box=value["box"],found=True,xyz_mm=[0.,0.,0.])) for value in core.get("hints",[])]
        result=loc(dict(found=hit["found"],reason=hit.get("reason"),**hit.get("position",{})))
        rows.append(dict(key=key,kind=group[1],z=z,positive=bool(m),windows=len(hints),errors=core["errors"],
                  drain=core["drain"],tiles=core["tiles"],labels=core.get("labels"),pixels=core["pixels"],
                  top=bool(hints and hints[0].get("localized")),any=any(v.get("localized") for v in hints),
                  confirmed=result,host_ms=r["host_ms"]))
    require(len(rows)==len(data),"missing case")
    summary={}
    for name in ("all","far",500,1000,2000,3000):
        subset=[v for v in rows if name in ("all",v["z"]) or name=="far" and v["z"]>=2000]
        if not subset:continue
        pos=[v for v in subset if v["positive"]]
        flat=[v for v in subset if not v["positive"]]
        observed=[v["confirmed"]["surface_mm"] for v in pos if v["confirmed"]["localized"]]
        summary[str(name)]=dict(n=len(pos),flat=len(flat),pixels=sum(v["pixels"] for v in subset),
           tiles=sum(v["tiles"] for v in subset),peak_labels=max(v["labels"] or 0 for v in subset),
           peak_drain=max(v["drain"] for v in subset),status=dict(Counter(str(v["errors"]) for v in subset)),
           hint_matched=sum(v["top"] for v in pos),any_matched=sum(v["any"] for v in pos),
           hint_false=sum(v["windows"]>0 for v in flat),confirmed=len(observed),
           wrong=sum(v["confirmed"]["found"] for v in pos)-len(observed),
           false=sum(v["confirmed"]["found"] for v in flat),ms=dist([v["host_ms"] for v in subset]),
           xyz_mm=dist(observed),within10=sum(v<=10 for v in observed))
    print(OUT/f.name,summary["all"],store(OUT/f.name,dict(tag=tag,source=sha(f),scorer=sha(Path(__file__)),
           summary=summary,train_only=True,physical=False,rows=rows),True),flush=True)
if __name__=="__main__":
    for stem in sys.argv[1:]:score(SIM/(stem+".json"))
