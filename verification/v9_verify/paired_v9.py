"""Train-only optical replay. Solver packets contain no scene identifier or truth."""
import argparse,time,psutil,shutil
from dev_cache import ctl,OUT,CACHE,np,get,sha,save,json,Path
from metrology_v9 import measure_box_v9
import cv2

ROOT=ctl.ROOT
GROUPS=("texture","photo","near_vga","carton","white")
LIMITS={500:1.,1000:1.5,2000:2.,3000:3.}

def snapshot():
    files=[Path(__file__),*sorted((ROOT/"software/host_pc").glob("*.py"))]
    files += [Path(__file__).with_name("dev_cache.py"),Path(ctl.__file__)]
    return {f.relative_to(ROOT).as_posix():sha(f) for f in files}


def observations(group):
    allowed={s for s,_,_ in ctl.shapes()}
    if group in ("carton","white"):
        d=CACHE.parent/"pose_train/pack01"
        pin=json.loads((d/"complete.json").read_text())
        design=json.loads((d/"design.json").read_text())
        if (pin["n"]!=160 or pin["records"]!=sha(d/"progress.jsonl") or
            pin["design"]!=sha(d/"design.json") or len(design["training"])!=80):raise ValueError("matrix seal")
        records=[json.loads(s) for s in (d/"progress.jsonl").read_text().splitlines()]
        samples=[r for r in records if r["look"]==group]
        if len(samples)!=80:raise ValueError("matrix count")
        for i,(r,p) in enumerate(zip(samples,design["training"])):
            f=d/f"{group}_{i:03d}.npz"
            if p["sample"] not in allowed or r["index"]!=i or r["filename"]!=f.name or sha(f)!=r["sha"]:
                raise ValueError("modified development observation")
            with np.load(f,allow_pickle=False) as pack:
                l,rr,q,conf,ideal=[pack[k] for k in ("left","right","q","conf","ideal")]
            yield (l,rr,q,dict(**p["cam"],conf_u8=conf)),ideal,dict(
                index=i,scene=p["sample"],truth=p["dims"],pitch=p["pitch"],yaw=p["yaw"],z=p["z"],
                clipped=r["clipped"],mae=r["mae"],fraction=r["coverage"],appearance=group,
                source=r["sha"],seed=p["seed"],epiy=p["epiy"],gain=p["gain"],du=p["du"],dv=p["dv"],blur=p["blur"])
    else:
        ids=json.loads((CACHE/group/"cases.json").read_text())
        if ids["group"]!=group or len(ids["rows"])!=40:raise ValueError("observation count")
        for i,t in enumerate(ids["rows"]):
            if t["info"]["scene"] not in allowed or t["file"]!=f"view_{i:03d}.npz":raise ValueError("not train")
            yield get(group,t),None,dict(index=i,**t["info"],appearance=group,source=t["sha256"])


def solve(packet,method):
    l,r,q,cam=packet
    for a in (l,r,q,cam.get("conf_u8")):
        if a is not None:a.flags.writeable=False
    if method=="joint_H":
        return ctl.measure_box_v6(l,r,q,mode="joint_H",z_min_mm=120,z_max_mm=4500,**cam)
    if method=="v7":return ctl.measure_box_v7(l,r,q,**cam)
    if method in ("m","ideal"):return measure_box_v9(l,r,q,**cam)
    raise ValueError("unknown estimator")


def measure(packet,ideal,method):
    if method=="ideal":
        l,r,q,cam=packet
        if ideal is None:raise ValueError("ideal map not available")
        packet=(l,r,ideal,{k:v for k,v in cam.items() if k!="conf_u8"})
    start=time.perf_counter()
    try:
        out=solve(packet,method)
    except (ValueError,IndexError,np.linalg.LinAlgError,cv2.error) as exc:
        if method in ("m","ideal"):raise
        out=dict(valid=False,reject_reason="exception:"+type(exc).__name__+":"+str(exc)[:90])
    ms=1000*(time.perf_counter()-start)
    info=out.get("fit",{})
    row=dict(method=method,valid=bool(out["valid"]),release=bool(out.get("publishable",False)),
             route=out.get("route"),ms=round(ms,2),veto=info.get("veto",[]))
    if out["valid"]:
        pred=np.array([out[k] for k in ("L_mm","W_mm","H_mm")])
        if not np.isfinite(pred).all() or min(pred)<=0:raise ValueError("bad numeric result")
        row.update(pred=pred.tolist(),normal=np.asarray(out["plane_n"]).tolist())
        if method in ("m","ideal"):
            row.update(geometry=info,pose={k:out[k] for k in ("center_table_mm","yaw_rad","dims_xy_mm","plane_d","desk_noise_px")})
    else:row.update(reason=out.get("reject_reason"))
    return row


def score(row,meta):
    x=dict(**row,**meta,passed=False)
    if row["method"]=="ideal":x.pop("mae",None);x.pop("fraction",None)
    if row["valid"]:
        ratio=np.asarray(row['pred'])/meta["truth"]
        error=100*(np.r_[ratio,ratio.prod()]-1)
        x["err"]=error.tolist()
        x["passed"]=bool(max(abs(error))<LIMITS[meta["z"]])
        normal=x["normal"]
        n=np.deg2rad(meta["pitch"])
        x["plane_angle"]=float(np.rad2deg(np.arccos(np.clip(abs(normal[1]*np.cos(n)+normal[2]*np.sin(n)),0.,1.))))
    return x


def run(name,group,methods):
    if not name.isalnum() or group not in GROUPS:raise ValueError("invalid development name")
    dest=OUT/f"paired_{name}_{group}"
    dest.mkdir()
    initial=snapshot()
    save(dest/"sources.json",dict(sources=initial,methods=methods,group=group,limits=LIMITS))
    for src in initial:
        p=ROOT/src
        if p.name.endswith("v9.py"):shutil.copyfile(p,dest/p.name)
    progress={m:[0,0,0,0,0] for m in methods}
    start=time.monotonic()
    with (dest/"scenes.jsonl").open("x",encoding="utf8") as f:
        for packet,ideal,meta in observations(group):
            wait=time.monotonic()
            while psutil.virtual_memory().available<1250*1024**2:
                if time.monotonic()-wait>2700:raise TimeoutError("system busy")
                time.sleep(5)
            outputs=[measure(packet,ideal,m) for m in methods]
            for rec in outputs:
                result=score(rec,meta)
                print(json.dumps(result,allow_nan=False,default=lambda o:o.tolist()),file=f,flush=True)
                p=progress[result["method"]]
                p[0]+=1;p[1]+=result["valid"];p[2]+=result["passed"];p[3]+=result["release"]
                p[4]+=result["release"] and not result["passed"]
            if meta["index"]%8==7:print(group,progress,round(time.monotonic()-start,1),flush=True)
    if snapshot()!=initial:raise RuntimeError("solver changed during trial")
    save(dest/"complete.json",dict(counts=progress,records=sha(dest/"scenes.jsonl"),sources=sha(dest/"sources.json")))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("groups",choices=GROUPS,nargs="+")
    p.add_argument("--methods",nargs="+",choices=("m","ideal","joint_H","v7"),default=["m"])
    a=p.parse_args()
    psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    for group in a.groups:run(a.name,group,a.methods)
