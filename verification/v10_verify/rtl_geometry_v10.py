"""Predict visible XYZ, strict meshes and diagnostic size on captured RTL.

Every case is a pair of rectified luminances and the core's Q6/confidence,
never the development renderer's disparity, scene key, or object properties.
"""
from rtl_replay_check import (pixels,entries,checked_run,check,Path,sha,require,
                              get,store,COUNT,OUT,sys,np,hashlib,re)
from train_io import ROOT,SIM,stamp
sys.path.insert(0,str(Path(__file__).resolve().parent))
from preview_benchmark import digest,verify
from geometry_v10.fast_location import preview
from geometry_v10.strip_selection import infer,screen,applicable,refine,select
from verify_guard import projection,reconstruct,layers,NMIN,build,encode,dump
from sampled_mesh_v10 import verify_measurements
import time,json
HERE=Path(__file__).parent

def sources():
    deps=[Path(__file__),HERE/"rtl_replay_check.py",HERE/"preview_benchmark.py",
          HERE/"rebuild_v10.py",HERE/"verify_guard.py",HERE/"preview_trial.py"]
    deps+=list((ROOT/"software/host_pc").glob("*.py"))
    deps+=[ROOT/"software/host_pc/geometry_v10"/(name+".py") for name in
           ("fast_location","preview","local_preview","rim_preview","strip_selection","profiled_panels")]
    return {p.relative_to(ROOT).as_posix():sha(p) for p in deps}

def clear(a):
    if isinstance(a,dict):return {k:clear(v) for k,v in a.items() if k not in ("ms","elapsed","elapsed_s")}
    if isinstance(a,list):return [clear(v) for v in a]
    return a

def inspect(samples,cam):
    raw=digest(samples)
    begin=time.perf_counter()
    prev,quick,quick_ms=preview(*samples,cam)
    observed=verify(samples,cam,quick)
    t=time.perf_counter()
    p,s,rec,bank=infer(*samples,cam)
    shape=screen(p,s,rec["current"],cam,samples[2].shape)
    model=projection(p,rec)
    v,w,_=reconstruct(samples,cam,p,rec)
    if len(v):verify_measurements(v,samples[0],samples[2],samples[3],cam)
    inside=layers(v,p,rec)["strict"] if w is not None else np.zeros(len(v),bool)
    if inside.sum()<NMIN:inside=np.zeros(len(v),bool)
    ids=build(v[inside],samples[0].shape,model,min_cos=2.**-.5)
    if w is not None:
        require(np.allclose(w@v["xyz"].astype(float),p["position"]["xyz_mm"],atol=1.e-5,rtol=8.e-8),"depth drift")
    long_ms=1000.*(time.perf_counter()-t)
    other,decision=shape,"out_of_scope"
    if applicable(shape):
        src=shape["candidate"]["source"]
        b=bank[src]
        extra=refine(samples,b["seed"],b["result"],False)
        other,decision=select(p,shape,cam,samples[2].shape,bank,{src:dict(rims=extra)})
    require(not shape["field_verified"] and not other["field_verified"] and not quick["field_verified"],
            "unwarranted field claim")
    require(digest(samples)==raw and prev["found"]==quick["found"],"pixel or preview detection change")
    # Only the full review can reopen a decline through measured bilateral relief.
    require(p["found"]==(prev["found"] or p["route"]=="recovered") and
            (p["route"]!="recovered" or (not prev["found"] and w is not None)),
            "unjustified changed decision")
    require(clear(json.loads(dump(prev)))==clear(json.loads(dump(rec["location"]))),"detector mismatch")
    row=dict(raw=raw,previous=prev,fast=quick,fast_evidence=observed,position=p,
             guarded=shape,reviewed=other,branch=decision,model=model,
             n=len(v),strict=int(inside.sum()),faces=len(ids),weighted=w is not None,
             ply=hashlib.sha256(encode(v[inside],ids)).hexdigest())
    raw_arrays=dict(v=v,w=np.empty(0) if w is None else w,strict=inside,ids=ids)
    return clear(json.loads(dump(row))),raw_arrays,dict(preview=quick_ms,geometry=long_ms,
                                        total=1000.*(time.perf_counter()-begin))

def one(d,idx,rec):
    j=rec["seq"]
    b=(d/f"depth_{j:03d}.bin").read_bytes()
    require(hashlib.sha256(b).hexdigest()==rec["sha"],"replay file changed")
    src=idx["rows"][j-1]
    cam=src["cam"] if j<=80 else idx["rows"][src.get("original",1)-1]["cam"]
    return pixels(b)[:4],cam

def predict(name,partial=False):
    d=checked_run(name)
    if not partial:print(check(d),flush=True)
    pins=sources()
    idx=get(d/"index.json")
    folder=SIM/("rtl_geometry_"+stamp())
    folder.mkdir()
    print(folder,flush=True)
    rows=[]
    start=time.perf_counter()
    for rec in entries(d,idx,partial):
        j=rec["seq"]
        samples,cam=one(d,idx,rec)
        info,arrays,runtime=inspect(samples,cam)
        path=folder/f"mesh_{j:03d}.npz"
        with path.open("xb") as f:np.savez(f,**arrays)
        rows.append(dict(seq=j,source=rec["sha"],geometry=info,arrays=sha(path),ms=runtime))
        if j==1 or j%5==0:print(j,round(time.perf_counter()-start,1),info["n"],info["faces"],info["guarded"]["state"],flush=True)
        if j>=83:require(info==rows[idx["rows"][j-1]["original"]-1]["geometry"],"repeated geometry differed")
    require(sources()==pins and (partial or len(rows)==COUNT),"incomplete or different sources")
    ref=OUT/(d.name+".json")
    result=dict(train_only=True,physical=False,calibrated_board=False,run=d.name,raw=sha(d/"index.json"),
                receipt=None if partial else sha(ref),partial=partial,rows=rows,sources=pins)
    print(store(folder/"index.json",result),flush=True)
    return folder

def load(name,verify=True):
    require(re.fullmatch(r"rtl_geometry_\d{8}_\d{6}_\d{6}",name),"unknown folder")
    folder=SIM/name
    report=get(folder/"index.json")
    require(report["train_only"] and not report["physical"] and not report["partial"] and
            not report["calibrated_board"] and report["sources"]==sources(),"inadmissible inputs")
    d=checked_run(report["run"])
    if verify:check(d)
    r=OUT/(d.name+".json")
    require(report["raw"]==sha(d/"index.json") and report["receipt"]==sha(r),"unbound hardware outputs")
    rows=report["rows"]
    for j,(e,a) in enumerate(zip(rows,get(r)["samples"],strict=True),1):
        require(e["seq"]==a["seq"]==j and e["source"]==a["sha"] and
                e["arrays"]==sha(folder/f"mesh_{j:03d}.npz"),"wrong source mesh")
    require(len(rows)==COUNT,"coverage")
    return d,folder,get(d/"index.json"),rows

if __name__=="__main__":predict(sys.argv[1],"--partial" in sys.argv)
