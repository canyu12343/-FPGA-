"""Score 40+40 existing optical TRAIN scenes. Static variants share scenes."""
from texture_transfer import (DIR,SIM,ROOT,TEMP,signature,sources,get,sha,np,Path,store,require)
from policy_score import geometry
from score import dimensions,dist
from location_score import summary
from test_contest_locator import reference
from camera_eval import location
from collections import Counter

def table(sub):
    v=summary(sub)
    for key in ("raw","review","retained","conditional","stress"):
        block=[r[key] for r in sub if key in r]
        v[key]=dict(n=len(block),ok=sum(p["good"] for p in block),max_pct=dist([p["max_pct"] for p in block]))
    return v

def run():
    p=SIM/"texture_transfer_a.json"
    staged=get(p)
    require(staged["sources"]==signature() and staged["train_only"] and not staged["physical"],"unknown observations")
    rows=[]
    for result,entry in zip(staged["data"],sources(),strict=True):
        g,i,f,cam,fields=entry
        require((result["group"],result["i"],result["input"])==(g,i,sha(f)),"order changed")
        meta=get(DIR/("texture" if g=="texture" else "photo")/"cases.json")["rows"][i]["info"]
        _,ref,_,box=reference(meta,cam,(720,1280))
        a=result["prediction"]
        m=a["position"]
        z=int(meta["z"])
        truth=dict(center=[0.,0.,z],dims=meta["truth"],yaw=meta["yaw"],tilt=meta["pitch"],roll=0.,cam=cam)
        new=location(dict(found=m["found"],reason="unsupported",**m.get("position",{})),ref,box)
        old=location(a["prior"],ref,box)
        s=a["shape"]
        r=dict(group=g,i=i,z=z,tilt=meta["pitch"],positive=True,previous=old,now=new,route=m["route"],
               method=s.get("candidate",{}).get("basis",s["state"]),points=a["points"],strict=a["strict"])
        if a["initial"]:r["raw"]=dimensions(a["initial"],truth,z)
        if s["state"]!="unresolved":r["review"]=geometry(s,truth,z)
        if s["state"]=="v9_retained":r["retained"]=r["review"]
        if s.get("limits",{}).get("conditional"):r["conditional"]=r["review"]
        if s.get("limits",{}).get("stable_under_camera_excursions"):r["stress"]=r["review"]
        rows.append(r)
    results={}
    for g in ("texture","photo","pre","post"):
        part=[r for r in rows if r["group"]==g]
        require(len(part)==40,"missing samples")
        sets={"all":part}
        sets.update({str(z):[r for r in part if r["z"]==z] for z in (2000,3000)})
        sets.update({str(t):[r for r in part if r["tilt"]==t] for t in set(r["tilt"] for r in part)})
        results[g]={k:table(b) for k,b in sets.items()}
        print(g,Counter(v["method"] for v in part))
        for k,v in results[g].items():
            print(k,v["n"],[(v[n]["localized"],v[n]["xyz_mm"][:2]) for n in ("previous","now")],
                [(v[n]["ok"],v[n]["n"]) for n in ("raw","review","retained","conditional","stress")])
    return dict(train_only=True,physical=False,prediction=sha(p),scorer=sha(Path(__file__)),rows=rows,summary=results)
if __name__=="__main__":print(store(SIM/"texture_transfer_scores.json",run(),True))

