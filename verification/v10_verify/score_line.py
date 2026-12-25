"""Per-arm numerical comparison. Unreleased numeric candidates only."""
from line_trial import Path,sha,get,SIM,store,require,stamp,load_bank,pins,sys
from train_io import OUT,np
from bundle_score import dimensions,dist,truth
from geometry_v10.line_bundle import geometry,unpack
from collections import Counter
import re

def study(name):
    match=re.fullmatch(r"line_(vga|matrix)_\d{8}_\d{6}_\d{6}",name)
    require(bool(match),"name")
    tag=match[1]
    p=SIM/(name+".json")
    d=get(p)
    require(d["basis"]==pins(tag) and d["tag"]==tag and d["train_only"] and not d["physical"],"pin")
    bank=load_bank(tag)
    return tag,d["rows"],bank,p

def summary(records):
    data={}
    for kind in sorted({k for r in records for k in r["fits"]}):
        ok=[r["fits"][kind] for r in records if kind in r["fits"]]
        data[kind]=dict(total=len(records),n=len(ok),good=sum(v["good"] for v in ok),
                err_pct=dist(np.abs([v["err_pct"] for v in ok])),gt10=sum(v["max_pct"]>=10 for v in ok),
                max_err_pct=dist([v["max_pct"] for v in ok]),center_mm=dist([v["center_mm"] for v in ok]))
    return data

def score(name):
    tag,results,bank,p=study(name)
    out=[]
    for k,z,key,m in truth(tag):
        r=results[k]
        values={}
        out.append(dict(i=k,box=bool(m),z=z,key=key,fits=values))
        if not m:continue
        for src,it in r["fits"].items():
            h=bank[k][src]
            sc=unpack(h["seed"]["table"])
            for method in ("line","panels","creases","border","joint","tiles","entry"):
                cand=it.get(method) if method in it else h["result"].get(method)
                if not cand or "q" not in cand:continue
                q=np.asarray(cand["q"])
                loc=np.linalg.norm(geometry(q,sc)[0]-m["center"])
                values[src+"_"+method]=dict(dimensions(q[3:],m,z),center_mm=float(loc))
    require(len(results)==len(out),"incomplete")
    groups={"all":[i for i in out if i["box"]]}
    kinds={"plain","far_vga","white"}
    for z in (500,1000,2000,3000):
        groups[str(z)]=[r for r in groups["all"] if r["z"]==z]
    for t in (True,False):
        for far in (True,False):
            groups[("far_" if far else "near_")+("white" if t else "carton")]=[
                r for r in groups["all"] if (r["key"][1] in kinds)==t and (r["z"]>=2000)==far]
    stats={k:summary(g) for k,g in groups.items()}
    for item,r in stats.items():
        if item not in ("all","far_carton","near_carton","far_white","near_white"):continue
        for which in ("surface","edges"):
            a=[r.get(which+"_"+k,{}) for k in ("entry","tiles","joint","border","line","panels","creases")]
            print(tag,item,which," ".join(str(z.get("good",0))+"/"+str(z.get("n",0)) for z in a))
    f=OUT/("assess_"+name+".json")
    print(f,store(f,dict(tag=tag,predictions=sha(p),scorer=sha(Path(__file__)),train_only=True,physical=False,
                         groups=stats,rows=out),True))
if __name__=="__main__":
    for f in sys.argv[1:]:score(f)
