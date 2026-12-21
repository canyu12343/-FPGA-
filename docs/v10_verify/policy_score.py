"""Scoring only after a complete policy run. Keep declines in every denominator."""
from train_io import np,Path,ROOT,SIM,sha,store,get,require
from policy_trial import records,frozen
from bundle_score import truth,dimensions,dist
from transfer_train import outline
from scipy.optimize import linear_sum_assignment
from collections import Counter
import sys

def geometry(a,m,z):
    if "station" in a:return dimensions(a["station"]["dimensions_mm"],m,z)
    t=a["candidate"]
    p=np.array(t["corners_xyz_mm"])
    d=np.linalg.norm(p[:,None]-outline(m)[None,:],axis=-1)
    match=d[linear_sum_assignment(d)]
    return dict(dimensions(t["spans_mm"],m,z),center_mm=float(np.linalg.norm(np.array(t["xyz_mm"])-m["center"])),
                corner_max_mm=float(max(match)),corner_mean_mm=float(np.mean(match)))

def summarize(rows):
    pos=[r for r in rows if r["box"]]
    neg=[r for r in rows if not r["box"]]
    out=dict(n=len(pos),flat=len(neg))
    for tag in ("raw","early","now","retained","conditional","stress"):
        h=[v[tag] for v in pos if tag in v]
        measured=[v for v in h if "center_mm" in v]
        out[tag]=dict(n=len(h),false=sum(tag in t for t in neg),ok=sum(t["good"] for t in h),
                      max_pct=dist([t["max_pct"] for t in h]),abs_pct=dist(abs(np.array([t["err_pct"] for t in h]))),
                      fitted=len(measured),center_mm=dist([t["center_mm"] for t in measured]),
                      corners_mm=dist([t["corner_max_mm"] for t in measured]))
    def ok(t,key):return bool(t.get(key,{}).get("good"))
    for before in ("raw","early"):
        j=[t for t in pos if before in t and "now" in t]
        out[before+"_pair"]=dict(n=len(j),prior=dist([t[before]["max_pct"] for t in j]),
            now=dist([t["now"]["max_pct"] for t in j]),
            change=sum(t["now"]["max_pct"]<t[before]["max_pct"]-1.e-6 for t in j),
            lost=sum(ok(t,before) and not ok(t,"now") for t in pos),
            new=sum(not ok(t,before) and ok(t,"now") for t in pos))
    return out

def stats(tag,bank,source):
    earlier={k:older for k,_,_,_,older in records(tag)}
    if tag=="matrix":
        initial={k:r["result"].get("initial") for k,r in get(SIM/"modes_a.json")["entries"].items()}
    else:
        items=get(SIM/"v9_baseline.json")["data"]
        initial={k:[r["initial"][n] for n in ("L_mm","W_mm","H_mm")] if r["initial"] else None
                 for k,r in items.items()}
    rows=[]
    for k,z,key,m in truth(tag):
        a=bank[k]
        b=earlier[k]
        label=a.get("candidate",{}).get("basis",a["state"])
        r=dict(i=k,z=z,key=key,box=bool(m),state=a["state"],route=label)
        if initial[k]:r["raw"]=dimensions(initial[k],m,z) if m else {}
        for rec,name in ((a,"now"),(b,"early")):
            if rec["state"]!="unresolved":r[name]=geometry(rec,m,z) if m else {}
        if a["state"]=="v9_retained":
            require(a["station"]["dimensions_mm"]==b["station"]["dimensions_mm"],"changed prior")
            r["retained"]=r["now"]
        limits=a.get("limits",{})
        if limits.get("conditional"):r["conditional"]=r["now"]
        if limits.get("stable_under_camera_excursions"):r["stress"]=r["now"]
        rows.append(r)
    require(len(rows)==len(bank) and len(set(r["i"] for r in rows))==len(bank),"missing population")
    groups={"all":rows}
    groups.update({str(z):[r for r in rows if r["z"]==z] for z in (500,1000,2000,3000)})
    groups.update({g:[r for r in rows if r["key"][0]==g] for g in sorted({r["key"][0] for r in rows})})
    if tag=="matrix":groups["720p"]=[r for r in rows if r["z"]>=2000]
    summary={k:summarize(v) for k,v in groups.items()}
    for name,v in summary.items():
        print(tag,name,v["n"],*[f"{v[k]['ok']}/{v[k]['n']}+{v[k]['false']}" for k in
                      ("raw","early","now","retained","conditional","stress")],v["now"]["max_pct"],
                      v["raw_pair"]["new"],v["raw_pair"]["lost"])
    return dict(tag=tag,train_only=True,physical=False,source=source,scorer=sha(Path(__file__)),
                summary=summary,routes=dict(Counter(t["route"] for t in rows)),rows=rows)
def run(tag):
    f=SIM/f"policy_{tag}_a.json"
    p=get(f)
    require(p["sources"]==frozen(tag) and p["tag"]==tag and p["train_only"] and not p["physical"],"invalid source")
    return stats(tag,p["data"],sha(f))
if __name__=="__main__":
    for tag in sys.argv[1:]:
        require(tag in ("matrix","vga"),"unsupported trial")
        print(store(SIM/f"policy_{tag}_scores.json",run(tag),True))
