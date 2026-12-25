"""Check the two-face policy on sealed predictions. GT read only in score()."""
from strip_trial import read,Path,ROOT,SIM,sha,get,store,require,stamp,sys
from train_io import OUT
from guard_trial import signature
from geometry_v10.strip_selection import select
from policy_trial import records
from contest_record_v9 import dump
from collections import Counter
import json,re

def pins(tag,raw):
    return dict(signature(),inference=sha(Path(__file__)),raw_profile=sha(raw),
        policy=sha(ROOT/"software/host_pc/geometry_v10/strip_selection.py"),
        previous=sha(SIM/"guarded_a.json"),pos=sha(SIM/f"refit_{tag}_a.json"))

def load(tag):
    prev=get(SIM/"guarded_a.json")
    require(prev["sources"]==signature() and prev["train_only"] and not prev["physical"],"unknown decision")
    return prev["data"][tag],get(SIM/f"refit_{tag}_a.json")["data"]

def run(name):
    tag,data,bank,f=read(name)
    start=pins(tag,f)
    prev,pos=load(tag)
    rows={}
    for k,cam,size,_,_ in records(tag):
        h,decision=select(pos[k],prev[k],cam,size,bank[k],data[k]["fits"])
        require(h["state"]==prev[k]["state"] and (h["state"]!="v9_retained" or h==prev[k]) and
                not h["field_verified"],"authority change")
        rows[k]=dict(digest=data[k]["digest"],shape=json.loads(dump(h)),decision=decision)
    require(start==pins(tag,f) and rows.keys()==prev.keys(),"partial selection")
    p=SIM/f"select_{name}.json"
    print(p,store(p,dict(rows=rows,sources=start,train_only=True,physical=False),True))

def score(name):
    from policy_score import geometry,truth,dist
    tag,data,bank,f=read(name)
    p=SIM/f"select_{name}.json"
    prev,pos=load(tag)
    report=get(p)
    require(pins(tag,f)==report["sources"] and report["train_only"] and not report["physical"],"unbound profiles")
    rows=[]
    for k,z,key,m in truth(tag):
        entry=report["rows"][k]
        item=dict(i=k,z=z,key=key,box=bool(m),route=entry["decision"])
        for s,h in (("prev",prev[k]),("new",entry["shape"])):
            if h["state"]!="unresolved":
                require(m is not None,"false positive "+k)
                item[s]=geometry(h,m,z)
        rows.append(item)
    groups={"all":rows,"720p" if tag=="matrix" else "far_vga":[t for t in rows if t["z"]>=2000]}
    for z in (500,1000,2000,3000):groups[str(z)]=[t for t in rows if t["z"]==z]
    for a in sorted({r["key"][0] for r in rows}):groups[a]=[r for r in rows if r["key"][0]==a]
    results={}
    for n,r in groups.items():
        add=Counter(v["route"] for v in r)
        a=dict(n=sum(v["box"] for v in r),flat=sum(not v["box"] for v in r),decision=dict(add))
        for key in ("prev","new"):
            t=[v[key] for v in r if key in v]
            a[key]=dict(n=len(t),ok=sum(v["good"] for v in t),max_pct=dist([v["max_pct"] for v in t]),
                        large=sum(v["max_pct"]>=10 for v in t),
                        center_mm=dist([v["center_mm"] for v in t if "center_mm" in v]),
                        corners_mm=dist([v["corner_max_mm"] for v in t if "corner_max_mm" in v]))
        def passed(item,k):return item.get(k,{}).get("good",False)
        a["gain"]=[v["i"] for v in r if passed(v,"new") and not passed(v,"prev")]
        a["lost"]=[v["i"] for v in r if passed(v,"prev") and not passed(v,"new")]
        results[n]=a
        print(n,a["n"],add["multiface"],a["prev"]["ok"],a["new"]["ok"],"+",len(a["gain"]),"-",len(a["lost"]))
    out=OUT/f"selected_{name}.json"
    print(out,store(out,dict(train_only=True,physical=False,tag=tag,raw=sha(p),rows=rows,summary=results),True))

if __name__=="__main__":
    fn={"run":run,"score":score}[sys.argv[1]]
    for name in sys.argv[2:]:fn(name)
