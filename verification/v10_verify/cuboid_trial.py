"""No changes to the release gate. Compare both radiance models at fixed coverage."""
from train_io import (ROOT,SIM,Path,sha,catalog,get,store,require,INPUT_SHA,np,image)
from radiance_trial import proposals,code_hashes
from position_trial import sources
from cuboid_review_v10 import evaluate
from baseline import read
from score import dimensions,refs,dist
from collections import Counter
import sys

def pins():
    names=("cuboid_review_v10","camera_envelope_v9","contest_precision_v9","contest_geometry_v9","binocular_meter_v9")
    files=[Path(__file__),SIM/"position_c.json",SIM/"radiance_a.json",SIM/"radiance_b.json"]+[
        ROOT/f"software/host_pc/{k}.py" for k in names]
    return {**sources(),**code_hashes(),**{p.name:sha(p) for p in files}}

def assemble():
    pinned=pins()
    inputs,_=catalog()
    pos=get(SIM/"position_c.json")
    a,b=[get(SIM/(k+".json")) for k in ("radiance_a","radiance_b")]
    require(a["sources"]==b["sources"]==code_hashes() and a["local"] and not b["local"] and
            pos["sources"]==sources(),"stale predictions")
    prior=read()
    rows={}
    for k,s in proposals():
        item=inputs[k]
        loc=pos["data"][k]
        require(item["raw"]==loc["raw"]==prior[k]["raw"],"changed observation")
        l,r,q,c=image(item["raw"])
        station={}
        if prior[k]["station"]:station["dimensions_mm"]=prior[k]["station"]
        row=evaluate((l,r),q,c,item["cal"],loc["guard"],station,s,a["data"][k],b["data"][k])
        rows[k]=row
    require(pinned==pins() and set(rows)==set(inputs),"incomplete set")
    return dict(sha=INPUT_SHA,train_only=True,physical=False,sources=pinned,data=rows)

def summarize(rows):
    group=dict(n=sum(v["box"] for v in rows),flat=sum(not v["box"] for v in rows))
    for tag in ("v9","v10","retained","extra","camera_test"):
        a=[r[tag] for r in rows if r["box"] and tag in r]
        group[tag]=dict(estimates=len(a),ok=sum(t["good"] for t in a),
                        false=sum(not r["box"] and tag in r for r in rows),
                        max_pct=dist([t['max_pct'] for t in a]),lwhv_pct=dist(np.abs([t['err_pct'] for t in a])))
    paired=[r for r in rows if r["box"] and "v9" in r and "v10" in r]
    group["joint"]=dict(n=len(paired),old=sum(r["v9"]["good"] for r in paired),
                        new=sum(r["v10"]["good"] for r in paired),
                        improved=sum(r["v10"]["max_pct"]<r["v9"]["max_pct"]-1.e-5 for r in paired),
                        lost=sum(r["v9"]["good"] and not r["v10"]["good"] for r in paired),
                        gain=sum(r["v10"]["good"] and not r["v9"]["good"] for r in paired))
    return group
def score(path):
    m=get(path)
    require(m["sha"]==INPUT_SHA and m["sources"]==pins() and m["train_only"] and not m["physical"],
            "different decisions")
    rows=[]
    priors=read()
    reasons=Counter()
    for k,z,key,obj in refs():
        a=m["data"][k]
        b=priors[k]
        r=dict(i=k,z=z,key=key,box=bool(obj),state=a["state"])
        rows.append(r)
        metric=lambda u:dimensions(u,obj[0],z) if obj else {}
        if b["initial"]:
            r["v9"]=metric([b["initial"][x] for x in ("L_mm","W_mm","H_mm")])
        if a["state"]=="unresolved":
            reasons[a["reason"]]+=1
            continue
        if b["station"]:
            require(a["state"]=="v9_retained" and a["station"]["dimensions_mm"]==b["station"],"override")
            r["v10"]=r["retained"]=metric(b["station"])
            continue
        d=a["candidate"]
        r["v10"]=metric(d["spans_mm"])
        r["model"]=d["model"]
        if obj:r["center_mm"]=float(np.linalg.norm(np.array(d["xyz_mm"])-obj[0]["center"]))
        if a.get("limits",{}).get("conditional"):
            r["extra"]=r["v10"]
            if a["limits"]["stable_under_camera_excursions"]:r["camera_test"]=r["v10"]
        else:reasons[a.get("reason","stress")]+=1
    require(len(rows)==572,"missing rows")
    tables={"all":summarize(rows)}
    for z in (500,1000,2000,3000):tables[str(z)]=summarize([a for a in rows if a["z"]==z])
    for g in ("legacy","nominal","offset","transfer","wire"):tables[g]=summarize([a for a in rows if a["key"][0]==g])
    return dict(train_only=True,physical=False,source=sha(path),reasons=dict(reasons),tables=tables,data=rows)
if __name__=="__main__":
    path=SIM/"cuboid_a.json"
    print(store(path,assemble(),True))
    val=score(path)
    print(store(SIM/"cuboid_a_scores.json",val,True))
    print(val["reasons"])
    for g,t in val["tables"].items():
        print(g,t["n"],*[f"{t[k]['ok']}/{t[k]['estimates']}+{t[k]['false']}flat" for k in
                         ("v9","v10","retained","extra","camera_test")],t["joint"])
