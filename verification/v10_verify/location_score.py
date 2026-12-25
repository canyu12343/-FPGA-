"""Evaluate the position policy with a fully replayable decision cache."""
from train_io import (image,catalog,require,sha,store,ROOT,INPUT_SHA,SIM,get,Path,np,stamp,OUT)
from pose_relief import tag
from relief_trial import pins
from stereo_location_v10 import choice,valid_proof,METHOD
from score import refs,dist
from collections import Counter
import sys

def source():
    f=[Path(__file__),ROOT/"software/host_pc/stereo_location_v10.py",SIM/"pose_relief_a.json",SIM/"relief_a.json"]
    return {**tag(),**{x.name:sha(x) for x in f}}
def candidates():
    val=get(SIM/"seeds_a.json")["data"]
    prior=get(SIM/"pose_a.json")["data"]
    table=get(SIM/"pose_relief_a.json")
    edge=get(SIM/"relief_a.json")
    require(table["sources"]==tag() and edge["sources"]==pins(),"mismatched signatures")
    for k,t in val.items():
        options={}
        for name,h,f in [("observed",prior[k].get("seed",{}),table),("outline",t,edge)]:
            if "start" not in h:continue
            options[name]=(h,f["data"][k]["start"])
        yield k,options

def proposal():
    inputs,_=catalog()
    v=source()
    out={}
    for k,opts in candidates():
        loc=inputs[k]["loc"]
        require(not loc["found"] or valid_proof(loc),"invalid prior")
        r=choice(loc,opts)
        out[k]=dict(raw=inputs[k]["raw"],method=r)
    require(v==source() and set(out)==set(inputs),"wrong count")
    return dict(train_only=True,physical=False,data=out,inputs=INPUT_SHA,sources=v)
def summary(rows):
    out=dict(n=sum(e["positive"] for e in rows),flat=sum(not e["positive"] for e in rows))
    for tag in ["previous","now"]:
        ok=[e[tag] for e in rows if e[tag].get("localized")]
        a=[v["surface_mm"] for v in ok]
        out[tag]=dict(detections=sum(e["positive"] and e[tag]["found"] for e in rows),localized=len(ok),
                false=sum(not e["positive"] and e[tag]["found"] for e in rows),
                iou=dist([v["iou"] for v in ok],(10,50)),
                xyz_mm=dist(a,(50,90,95)),within10=sum(v<=10. for v in a),within20=sum(v<=20. for v in a))
    paired=[e for e in rows if e["previous"].get("localized") and e["now"].get("localized")]
    delta=[e["now"]["surface_mm"]-e["previous"]["surface_mm"] for e in paired]
    out.update(loss=sum(e["previous"].get("localized",False) and not e["now"].get("localized",False) for e in rows),
               gain=sum(e["now"].get("localized",False) and not e["previous"].get("localized",False) for e in rows),
               paired=dict(n=len(delta),delta_mm=dist(delta),improved=sum(x<-.01 for x in delta),
                           worse=sum(x>.01 for x in delta),worse10=sum(x>10. for x in delta)),
               routes=dict(Counter(e["route"] for e in rows)))
    return out
def evaluate(path):
    from camera_eval import location
    a=get(path)
    inputs,_=catalog()
    require(a["inputs"]==INPUT_SHA and a["sources"]==source() and a["train_only"] and not a["physical"],"stale")
    records=[]
    for k,z,key,obj in refs():
        item=a["data"][k]
        require(item["raw"]==inputs[k]["raw"],"changed image")
        v=item["method"]
        now=dict(found=v["found"],reason="no_confirmation",**v.get("position",{}))
        prev=inputs[k]["loc"]
        def score(x):return location(x,*obj[1][-2:]) if obj else dict(found=x["found"])
        records.append(dict(i=k,key=key,range_mm=z,raw=item["raw"],positive=bool(obj),
            previous=score(prev),now=score(now),route=v["route"],source=v["source"]))
    require(len(records)==572,"missing record")
    stats={"all":summary(records)}
    for z in [500,1000,2000,3000]:stats[str(z)]=summary([e for e in records if e["range_mm"]==z])
    for g in ("nominal","legacy","offset","transfer","wire"):stats[g]=summary([e for e in records if e["key"][0]==g])
    return dict(sha=sha(path),physical=False,train_only=True,method=METHOD,stats=stats,data=records)
def run(label):
    path=SIM/(label+".json")
    print(store(path,proposal(),True))
    result=evaluate(path)
    print(store(SIM/(label+"_scores.json"),result,True))
    for key,t in result["stats"].items():
        print(key,t["n"],"new/lost",t["gain"],t["loss"],"matched/false/10mm/median/p90")
        print(*[(a["localized"],a["false"],a["within10"],*a["xyz_mm"][:2]) for a in [t["previous"],t["now"]]])
if __name__=="__main__":run(sys.argv[1])
