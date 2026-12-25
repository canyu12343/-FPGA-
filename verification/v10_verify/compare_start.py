"""Keep the v9 numeric output, released output and experiments separate."""
from train_io import (SIM,Path,sha,store,get,catalog,INPUT_SHA,require,np)
from baseline import read
from pose_trial import code
from score import refs,dimensions,dist
from silhouette_seed_v10 import geometry,unpack
from collections import Counter

def compare():
    m=get(SIM/"pose_a.json")
    require(m["sources"]==code() and m["inputs"]==INPUT_SHA and m["train_only"] and not m["physical"],
            "modified predictions")
    data=m["data"]
    base=read()
    a=get(SIM/"profile_a.json")["data"]
    seeds=get(SIM/"seeds_a.json")["data"]
    out=[]
    for k,z,key,obj in refs():
        stats={}
        r=dict(i=k,z=z,key=key,box=bool(obj),methods=stats)
        out.append(r)
        if not obj:continue
        ref=obj[0]
        def count(tag,pose,t):
            s=dimensions(pose[3:],ref,z)
            xyz=geometry(np.array(pose),unpack(t))[0]
            s["center_mm"]=float(np.linalg.norm(xyz-np.asarray(ref["center"])))
            stats[tag]=s
        b=base[k]
        for tag in ("station","panel"):
            if b[tag]:stats[tag]=dimensions(b[tag],ref,z)
        if "pose" in b:count("v9",b["pose"],b["table"])
        if data[k].get("seed"):
            t=data[k]["seed"]
            count("table",t["start"],t["table"])
            for name,p in data[k]["poses"].items():count("prior_"+name,p,t["table"])
        if k in seeds and "start" in seeds[k]:
            for name,p in a[k]["poses"].items():count("contour_"+name,p,seeds[k]["table"])
    return out

def show(rows):
    tags=["v9","table","prior_outer","prior_seams","contour_outer","contour_seams","station","panel"]
    for z in (0,500,1000,2000,3000):
        group=[e["methods"] for e in rows if e["box"] and (not z or e["z"]==z)]
        print(z,len(group),"n/ok by method")
        print(" ".join(str(len([v for v in group if a in v]))+"/"+str(sum(v.get(a,{}).get("good",False) for v in group)) for a in tags))
        print("additional vs v9",[(sum(t in v and v[t]["good"] and not v.get("v9",{}).get("good") for v in group),
                                      sum(t in v and not v[t]["good"] and bool(v.get("v9",{}).get("good")) for v in group)) for t in tags[1:6]])
    print("tags",tags)

if __name__=="__main__":
    r=compare()
    print(store(SIM/"start_scores.json",dict(rows=r,source=sha(SIM/"pose_a.json"),
          code=sha(Path(__file__)),train_only=True,physical=False),True))
    show(r)
