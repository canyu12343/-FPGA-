"""Evaluate fixed hardware models only after a complete TRAIN prediction pass."""
from tile_survey import sources,Path,SIM,OUT,sha,get,store,require,sys,np
from bundle_score import truth,dist
from camera_eval import reference,location
import re
def score(name,tag,pin=sources,label="tile_survey"):
    require(re.fullmatch(label+"_"+tag+r"_\d{8}_\d{6}_\d{6}",name),"unknown input")
    path=SIM/(name+".json")
    data=get(path)
    require(data["sources"]==pin() and data["tag"]==tag and data["train_only"] and not data["physical"],"stale survey")
    bank=data["rows"]
    modes=set().union(*(v["modes"] for v in bank.values()))
    rows=[]
    for k,z,key,m in truth(tag):
        fit={}
        if m:ref,bbox=reference(m)[-2:]
        for n in modes:
            r=bank[k]["modes"].get(n,dict(found=False,reason="no_support"))
            status=location(r,ref,bbox) if m else dict(found=r["found"])
            fit[n]=dict(status,starts=r.get("labels"),over=r.get("reason")=="labels")
        rows.append(dict(i=k,z=z,box=bool(m),kind=key[1],fits=fit))
    require(set(r["i"] for r in rows)==set(bank),"changed data")
    stats={}
    for g in ("all","far","near","white","carton",500,1000,2000,3000):
        subset=[x for x in rows if g in ("all",x["z"],x["kind"]) or g=="near" and x["z"]<2000 or g=="far" and x["z"]>=2000]
        if not subset:continue
        table={}
        for n in modes:
            pos=[x["fits"][n] for x in subset if x["box"]]
            neg=[x["fits"][n] for x in subset if not x["box"]]
            e=[r["surface_mm"] for r in pos if r["localized"]]
            table[n]=dict(count=len(pos),flat=len(neg),fp=sum(a["found"] for a in neg),
                   saturation=sum(r["over"] for r in pos+neg),matched=len(e),wrong=sum(a["found"] for a in pos)-len(e),
                   within10=sum(v<=10 for v in e),xyz=dist(e),labels=dist([r["starts"] for r in pos if r["starts"] is not None],(50,90,100)))
        stats[str(g)]=table
    print(tag,store(OUT/(name+".json"),dict(sha256=sha(path),train_only=True,physical=False,scorer=sha(Path(__file__)),
               summary=stats,rows=rows),True),flush=True)
if __name__=="__main__":
    for t,n in zip(("matrix","vga"),sys.argv[1:],strict=True):score(n,t)
