"""Reusable development stimuli, independent solvers. Only fixed TRAIN paths.
Independent experiment, never opens a holdout image or changes the frozen run.
"""
import argparse,hashlib,json,time,sys,shutil
from pathlib import Path
import dev_control as ctl
import numpy as np

ROOT=ctl.ROOT
CACHE=ROOT/".sim_out/v9/optical_train"
OUT=ROOT/"verification/board_test_kit/results_v9"
GROUPS=("exact","texture","mesh","near_vga","photo")
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,x):
    with p.open("x",encoding="utf8") as f:json.dump(x,f,indent=2,allow_nan=False)
def stimuli(group):
    for scene,dims,yaw in ctl.shapes():
        if group=="mesh":
            path=ctl.TRAIN/scene/"annotations.json"
            if ctl.TRAIN.resolve() not in path.resolve().parents:raise RuntimeError("need train")
            data,meta=ctl.parcel.load(path)
            yield data,dict(scene=scene,truth=meta["gt"],yaw=meta["yaw"],pitch=float(np.degrees(
                np.arcsin(abs(meta["normal"][2])))),z=meta["distance"],category=meta["category"])
            continue
        for pitch in [23.5,65.]:
            for z in ([500,1000,2000,3000] if group=="exact" else [500,1000] if group=="near_vga" else [2000,3000]):
                args=dict(variant="exact",appearance="plain")
                if group!="exact":args=dict(variant="matcher",appearance="texture")
                if group=="near_vga":args.update(size="480")
                if group=="photo":args.update(appearance="paper")
                data,audit=ctl.render(dims,z,pitch,yaw,**args)
                yield data,dict(scene=scene,truth=dims.tolist(),yaw=yaw,pitch=pitch,z=z,**audit)
def sources(group):
    paths=[Path(__file__),Path(ctl.__file__),Path(ctl.parcel.__file__)]
    paths+=sorted(ctl.TRAIN.glob("*/annotations.json"))
    if group=="mesh":paths+=sorted(ctl.TRAIN.glob("*/model/model.obj"))
    paths+=sorted((ROOT/"verification/sim_python").glob("*.py"))
    paths+=[ROOT/"software/host_pc/plane_model_v7.py"]
    return {p.relative_to(ROOT).as_posix():sha(p) for p in paths}
def prepare(group):
    dest=CACHE/group
    dest.mkdir(parents=True,exist_ok=False)
    rows=[]
    hashes=sources(group)
    start=time.time()
    for index,((l,r,q,cam),meta) in enumerate(stimuli(group)):
        path=dest/f"view_{index:03d}.npz"
        conf=cam.get("conf_u8")
        np.savez(path,left=l,right=r,q=q,**({"conf":conf} if conf is not None else {}))
        row=dict(info=meta,file=path.name,sha256=sha(path),cam={k:float(v) for k,v in cam.items() if k!="conf_u8"})
        rows.append(row)
        if (index+1)%4==0:print(group,index+1,round(time.time()-start,1),flush=True)
    if hashes!=sources(group):raise RuntimeError("source changed")
    save(dest/"cases.json",dict(rows=rows,source=hashes,group=group))
def get(group,record):
    if group not in GROUPS:raise ValueError("not a development group")
    path=(CACHE/group/record["file"]).resolve(strict=True)
    if path.parent!=(CACHE/group).resolve() or not path.name.startswith("view_") or path.suffix!=".npz":
        raise ValueError("development cache path")
    if sha(path)!=record["sha256"]:raise RuntimeError("changed observation")
    with np.load(path,allow_pickle=False) as data:
        return data["left"],data["right"],data["q"],dict(**record["cam"],conf_u8=data.get("conf"))
def run(group,name,method,use_reference=False,burst=None,burst_id=None):
    if not name.replace("_","").isalnum():raise ValueError("name")
    dest=OUT/f"fit_{name}_{group}"
    casefile=CACHE/group/"cases.json"
    if group not in GROUPS:raise ValueError("unknown group")
    inputs=json.loads(casefile.read_text())
    train={view for view,_,_ in ctl.shapes()}
    if inputs["group"]!=group or len(inputs["rows"])!={"mesh":10,"exact":80}.get(group,40):
        raise ValueError("incomplete development cache")
    if any(r["info"]["scene"] not in train or r["file"]!=f"view_{i:03d}.npz"
           for i,r in enumerate(inputs["rows"])):
        raise ValueError("non-train sample in development cache")
    temporal=None
    if burst:
        if group!="photo" or not burst_id or not burst_id.isalnum():
            raise ValueError("only prepared paper development bursts")
        temporal=CACHE.parent/"bursts_train"/burst_id
        batch=json.loads((temporal/"manifest.json").read_text())
        if (batch["parent"]!=sha(casefile) or batch["start"]!=sha(temporal/"start.json") or
                len(batch["rows"])!=len(inputs["rows"])):
            raise ValueError("burst_incomplete_or_modified")
    elif burst_id:raise ValueError("select pre or post")
    if method=="v9":
        import observed_cuboid_v9 as engine
        solver=engine.measure
    elif method=="v7":solver=ctl.measure_box_v7
    elif method=="joint_H":
        def solver(l,r,q,**cam):
            return ctl.measure_box_v6(l,r,q,mode="joint_H",z_min_mm=120,z_max_mm=4500,**cam)
    else:raise ValueError(method)
    if use_reference:
        from dev_reference import REF
        if method!="v9" or group in ("mesh","exact"):raise ValueError("reference_not_available")
        ref=REF/group
        ref_info=json.loads((ref/"manifest.json").read_text())
        if ref_info["origin"]!=sha(casefile):raise ValueError("wrong_reference_set")
    dest.mkdir()
    files=[Path(__file__),*sorted((ROOT/"software/host_pc").glob("*.py"))]
    def signature():return {p.name:sha(p) for p in files}
    source=signature()
    shutil.copyfile(__file__,dest/"dev_cache.py")
    if method=="v9":
        for script in ("observed_cuboid_v9.py","plane_alignment_v9.py","contour_likelihood_v9.py","desk_contrast_v9.py","contour_psf_v9.py"):
            shutil.copyfile(ROOT/"software/host_pc"/script,dest/script)
    save(dest/"manifest.json",dict(sources=source,stimuli=sha(casefile),method=method,group=group,
              empty_reference=sha(ref/"manifest.json") if use_reference else None,
              burst=burst,burst_id=burst_id,batch=sha(temporal/"manifest.json") if temporal else None))
    rows=[]
    with (dest/"scenes.jsonl").open("x",encoding="utf8") as f:
        for ix,record in enumerate(inputs["rows"]):
            l,r,q,cam=get(group,record)
            if temporal:
                fburst=temporal/f"burst_{ix:03d}.npz"
                if batch["rows"][ix]["index"]!=ix or sha(fburst)!=batch["rows"][ix]["sha256"]:
                    raise ValueError("burst_hash_mismatch")
                with np.load(fburst,allow_pickle=False) as z:
                    l,r,q=z["left"],z["right"],z[burst]
                    cam["conf_u8"]=z[burst+"_conf"]
            if use_reference:
                file=ref/f"empty_{ix:03d}.npy"
                if sha(file)!=ref_info["hashes"][file.name]:raise ValueError("reference_changed")
                cam["empty_pair"]=np.load(file,allow_pickle=False)
            start=time.perf_counter()
            try:
                out=solver(l,r,q,**cam)
            except (ValueError,IndexError,np.linalg.LinAlgError) as e:
                if method=="v9":raise
                out=dict(valid=False,reject_reason="exception:"+type(e).__name__+":"+str(e)[:120])
            meta=record["info"]
            if temporal:
                # The stored foreground MAE and coverage are for the original
                # single frame. Do not present them as fusion diagnostics.
                meta={k:v for k,v in meta.items() if k not in ("mae","fraction")}
            row=dict(index=ix,**meta,valid=bool(out["valid"]),route=out.get("route"),fit=out.get("fit",{}),
                     ms=round(1000*(time.perf_counter()-start),1),release=bool(out.get("publishable",False)),passed=False)
            if not out["valid"]:row.update(reason=out.get("reject_reason"))
            else:
                dims=np.array([out[k] for k in ("L_mm","W_mm","H_mm")])
                row["pose"]={k:out[k] for k in ("center_table_mm","yaw_rad","dims_xy_mm","plane_n","plane_d","desk_noise_px") if k in out}
                ratio=dims/np.array(meta["truth"])
                err=100*(np.r_[ratio,ratio.prod()]-1)
                tol={500:1.,1000:1.5,2000:2.,3000:3.}.get(meta["z"])
                row.update(pred=dims.tolist(),err=err.tolist(),
                           passed=bool(max(abs(err))<tol) if tol is not None else None)
            line=json.dumps(row,allow_nan=False,default=lambda x:x.tolist())
            print(line,file=f,flush=True)
            rows.append(row)
            if len(rows)%8==0:print(name,group,len(rows),flush=True)
    if signature()!=source:raise ValueError("solver changed during test")
    result={}
    for key in sorted(set("mesh" if group=="mesh" else f"{r['pitch']}/{r['z']}" for r in rows)):
        sub=[r for r in rows if key=="mesh" or f"{r['pitch']}/{r['z']}"==key]
        err=[r["err"] for r in sub if r["valid"]]
        result[key]=dict(n=len(sub),valid=len(err),release=sum(r["release"] for r in sub),
            passed=sum(bool(r["passed"]) for r in sub) if group!="mesh" else None,
            gated=sum(bool(r["passed"]) and r["release"] for r in sub) if group!="mesh" else None,
            abs_p50_p90=np.percentile(np.abs(err),[50,90],axis=0).tolist() if err else None,
            median_ms=float(np.median([r["ms"] for r in sub])))
    save(dest/"summary.json",result)
    print({k:[v["passed"],v["valid"],v["n"]] for k,v in result.items()})
if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("action",choices=("prepare","run"))
    ap.add_argument("group",nargs="+",choices=GROUPS)
    ap.add_argument("--name")
    ap.add_argument("--use-reference",action="store_true")
    ap.add_argument("--burst",choices=("pre","post"))
    ap.add_argument("--burst-id")
    ap.add_argument("--method",default="v9",choices=("v9","v7","joint_H"))
    a=ap.parse_args()
    for g in a.group:
        if a.action=="prepare":prepare(g)
        elif not a.name:ap.error("specify --name")
        else:run(g,a.name,a.method,a.use_reference,a.burst,a.burst_id)

