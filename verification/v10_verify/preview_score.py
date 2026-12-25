"""Score committed preview locations. Never adjust the released detector."""
from preview_trial import pins, SIM, get, np, require, Path, store, sha
from train_io import stamp,OUT
from bundle_score import truth
from location_score import summary
from camera_eval import reference,location
from collections import Counter
import re,sys

def evaluation(name):
    m=re.fullmatch(r"preview_(vga|matrix)_\d{8}_\d{6}_\d{6}",name)
    require(m,"unknown preview")
    path=SIM/(name+".json")
    tag=m[1]
    data=get(path)
    require(data["train_only"] and not data["physical"] and data["sources"]==pins() and data["tag"]==tag,"invalid run")
    rows=[]
    counts=Counter()
    for k,z,key,obj in truth(tag):
        r=data["records"][k]
        old,preview=r["old"],r["pred"]
        if obj:
            ref,box=reference(obj)[-2:]
            earlier=location(old,ref,box)
            now=location(dict(found=preview["found"],reason="unavailable",**preview.get("position",{})),ref,box)
        else:earlier,now=[dict(found=p["found"]) for p in (old,preview)]
        counts[preview.get("reason","updated")]+=1
        rows.append(dict(i=k,z=z,key=key,positive=bool(obj),previous=earlier,now=now,route=preview["route"],
                         cost_ms=r["cost_ms"]))
    require(len(rows)==len(data["records"]),"missing predictions")
    groups={"all":rows}
    groups.update({str(z):[e for e in rows if e["z"]==z] for z in (500,1000,2000,3000)})
    if tag=="matrix":groups["720p"]=[e for e in rows if e["z"]>=2000]
    for sub in set(r["key"][0] for r in rows):groups[sub]=[x for x in rows if x["key"][0]==sub]
    result={}
    for g,subset in groups.items():
        stats=summary(subset)
        stats["time_ms"]=np.percentile([r["cost_ms"] for r in subset],[50,90,99],axis=0).round(3).tolist()
        result[g]=stats
        if g in ("all","720p","wire") or g.isdigit():
            print(tag,g,stats["n"],stats["now"]["localized"],stats["now"]["false"],
                [stats[s]["within10"] for s in ("previous","now")],stats["now"]["xyz_mm"][:2],
                stats["gain"],stats["loss"],[a[-1] for a in stats["time_ms"]])
    print(counts)
    return dict(rows=rows,summary=result,counts=dict(counts),source=sha(path),input=name)
if __name__=="__main__":
    path=OUT/f"preview_{stamp()}.json"
    obj={k:evaluation(a) for k,a in zip(("vga","matrix"),sys.argv[1:],strict=True) if a.startswith("preview_"+k+"_")}
    require(len(obj)==2,"matrix and vga required")
    print(path,store(path,dict(results=obj,train_only=True,physical=False,scorer=sha(Path(__file__)))))
