"""Diagnostic only. No emitted location until there is independent validation."""
from train_io import Path,ROOT,SIM,OUT,sha,get,store,require,stamp,np,sys
from stereo_material import inputs
from geometry_v10.tile_gate import inspect
from geometry_v10.fast_location import refine
from contest_record_v9 import dump
from time import perf_counter
import json
def sig():
    files=[Path(__file__),ROOT/"software/host_pc/geometry_v10/tile_gate.py",ROOT/"software/host_pc/geometry_v10/plane_commands.py",
           ROOT/"software/host_pc/geometry_v10/fast_location.py",*sorted((ROOT/"software/host_pc").glob("*.py"))]
    return {p.name:sha(p) for p in files}

def attempt(a,cam):
    start=perf_counter()
    decision,windows=inspect(*a,cam)
    ms=1000.*(perf_counter()-start)
    info=dict(result=decision,proposals=windows,ms=ms)
    if decision["found"]:
        try:info["preview"]=refine(decision["proof"],a[:2],*a[2:],cam)
        except ValueError as e:info["warning"]=str(e)
    info["total"]=1000.*(perf_counter()-start)
    return json.loads(dump(info))

def test(tag):
    require(tag in ("matrix","vga"),"TRAIN only")
    before=sig()
    rows={}
    for k,key,a,cam in inputs(tag):
        result=attempt(a,cam)
        rows[k]=dict(src=key,**result)
        if len(rows)%100==0:print(tag,len(rows),flush=True)
    require(before==sig() and len(rows)==(160 if tag=="matrix" else 572),"source or count")
    f=SIM/f"tile_geometry_{tag}_{stamp()}.json"
    print(f,store(f,dict(sources=before,tag=tag,rows=rows,train_only=True,physical=False)),flush=True)
    return f
def score(f):
    from bundle_score import truth,dist
    from camera_eval import location,reference
    from collections import Counter
    g=get(f)
    require(g["sources"]==sig() and g["train_only"] and not g["physical"],"changed inputs")
    rows=[]
    for k,z,key,m in truth(g["tag"]):
        info=g["rows"][k]
        decision=info["result"]
        ok=decision["found"]
        first=decision.get("proof",decision)
        if m:ref,box=reference(m)[-2:]
        grad=info.get("preview",{})
        def ev(a):return location(a,ref,box) if m else dict(found=a["found"])
        app=ev(first)
        prev=ev(dict(found=ok,reason="no_gate",**grad["position"])) if grad.get("position") else app
        expected=[ev(dict(found=True,box=b["box"],xyz_mm=[0.,0.,0.])).get("localized") for b in info["proposals"]]
        rows.append(dict(i=k,z=z,kind=key[1],box=bool(m),any=any(expected),proposals=len(expected),
                         found=ok,roi=app,preview=prev,evidence=first.get("evidence"),ms=info["ms"],total=info["total"]))
    require(len(rows)==len(g["rows"]),"incomplete")
    summaries={}
    for group in ("all","far",500,1000,2000,3000):
        sub=[r for r in rows if group=="all" or group==r["z"] or group=="far" and r["z"]>=2000]
        p=[r for r in sub if r["box"]]
        n=[r for r in sub if not r["box"]]
        rec=dict(n=len(p),flat=len(n),fp=sum(r["found"] for r in n),matched_hint=sum(r["any"] for r in p),
                 methods=dict(Counter(r["evidence"] or "none" for r in p)),ms=dist([r["ms"] for r in sub]),
                 total=dist([r["total"] for r in sub]))
        for v in ("roi","preview"):
            vals=[e[v]["surface_mm"] for e in p if e[v]["localized"]]
            rec[v]=dict(matched=len(vals),wrong=sum(r["found"] for r in p)-len(vals),
                        within10=sum(x<=10. for x in vals),mm=dist(vals))
        summaries[str(group)]=rec
        if group in ("all","far"):print(group,rec)
    print(store(OUT/f.name,dict(sha=sha(f),source=sig(),summary=summaries,rows=rows),True))
if __name__=="__main__":
    for tag in sys.argv[1:]:score(test(tag))
