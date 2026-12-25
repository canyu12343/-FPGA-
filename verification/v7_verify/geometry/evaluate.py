"""Use python -B -s. All model input is image/depth/calibration only."""
import os,sys,json,site,hashlib,math
from pathlib import Path
for k in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS"):os.environ[k]="1"
import numpy as np
sys.path.append(site.getusersitepackages())
import cv2
cv2.setNumThreads(1)
SRC=Path(__file__).resolve().parents[3]
ROOT=Path(os.environ.get("GEO_DATA",SRC))
EXT=ROOT/"datasets_external"
OUT=ROOT/"board_test_kit/results_v7/external_geo_01"
FIELD=ROOT/"verification/teammate_field_kit"
sys.path[:0]=[str(SRC/p) for p in ("software/host_pc","verification/sim_python")]+[str(EXT),str(OUT/"original")]
import metrology_initial as initial
import metrology_v7 as live
import plane_model_v7 as pm
import metrology_v6 as joint
from inspect_datasets import load_mosd_pcd
import parcel


def angle(x,y):
    return math.degrees(math.acos(np.clip(abs(np.dot(x,y)),0,1)))


def mosd(p,methods):
    d=load_mosd_pcd(p)
    z=d['z'].astype(float)*1000
    valid=np.isfinite(z)&(z>0)&np.isfinite(d["x"])&np.isfinite(d["y"])
    y,x=np.nonzero(valid)
    def intr(coord,axis):
        f,c=np.polyfit((1000*d[coord][valid]/z[valid])[::13],axis[::13],1)
        return f,c
    fx,cx=intr("x",x)
    fy,cy=intr("y",y)
    rays=pm.rays_for(z.shape,fx,fy,cx,cy)
    fb=fx*30.4
    disp=np.divide(fb,z,out=np.zeros_like(z),where=valid)
    gray=cv2.cvtColor(d["bgr"],cv2.COLOR_BGR2GRAY)
    xyz=np.stack([d[k] for k in ("x","y","z")],axis=2).astype(float)*1000
    # Reference normal from labelled 3D points only used by the scorer.
    lab=d["label"]
    table=(lab>=1)&(lab<=9)&valid
    fg=(lab>=20)&valid
    pts=xyz[table]
    _,evec=np.linalg.eigh(np.cov(pts.T))
    true=evec[:,0]
    wt=valid.astype(float)
    for method in methods:
        result=dict(scene=p.stem,method=method,instances=len(np.unique(lab[fg]//10)))
        found=np.zeros_like(valid)
        desk=found
        allfg=found
        try:
            if method=="joint_H":
                pl=joint.fit_parallel_planes(disp,valid,valid,wt,fx,fy,cx,cy,30.4,120,4500,True)
                if not pl['valid']:raise ValueError(pl["reject_reason"])
                n,b=pl["n"],pl["d"]
                found=pl["mask"]&valid
                allfg=found
                result["noise_mm"]=pl["sig_noise"]
            else:
                engine=pm if method=="v7_old" else live
                pl=engine.select_support_plane(rays,disp,valid,wt,fb)
                n,b=pl["n"],pl["d"]
                result["noise_mm"]=pl["noise"]*b/np.median(disp[pl["mask"]])
            result["normal_deg"]=angle(n,true)
            desk=valid&(abs(xyz@n+b)<=6.)
            if method!="joint_H":
                if method=="v7_new":
                    allfg=live.foreground_mask(pl,disp,valid,gray)
                _,found=engine.classify_surface_points(pl,disp,valid,gray)
                if method=="v7_old":allfg=found
        except (ValueError,np.linalg.LinAlgError) as e:
            result["reason"]=str(e)
        scope=table|fg
        result.update(desk_iou=(desk&table).sum()/((desk|table)&scope).sum(),
                      desk_acc=((desk==table)&scope).sum()/scope.sum(),
                      recall=(found&fg).sum()/max(1,fg.sum()),
                      all_recall=(allfg&fg).sum()/max(1,fg.sum()),
                      precision=(allfg&fg).sum()/max(1,(allfg&scope).sum()))
        yield result


def sizes(scene,data,truth,methods):
    l,r,q,cal=data
    L,W,H=truth.get("gt",[None]*3)
    for method in methods:
        result=dict(scene=scene,method=method,**{k:v for k,v in truth.items() if k!="normal"})
        try:
            if method=="joint_H":
                out=joint.measure_box_v6(l,r,q,**cal,mode="joint_H",z_min_mm=120.,z_max_mm=4500.)
            else:
                fn=initial.measure_box_v7 if method=="v7_old" else live.measure_box_v7
                out=fn(l,r,q,**cal)
            if not out["valid"]:
                diag=out.get("diagnostic",{})
                if diag.get("valid"):
                    result["diagnostic_only"]=[diag[k] for k in ("L_mm","W_mm","H_mm")]
                elif diag:result["diagnostic_failure"]=diag.get("reject_reason")
                raise ValueError(out["reject_reason"])
            a=np.array([out[k] for k in ("L_mm","W_mm","H_mm","volume_mm3")])
            if not np.all(np.isfinite(a)):raise ValueError("non_finite")
            result["pred"]=a.tolist()
            if "publishable" in out:result["publishable"]=out["publishable"]
            if "surface_warning" in out:result["warning"]=out["surface_warning"]
            if L:
                result["errors"]=(100*(a/[L,W,H,L*W*H]-1)).tolist()
                result["worst"]="LWHV"[np.argmax(np.abs(result["errors"]))]
            if "normal" in truth:result["normal_deg"]=angle(out["plane_n"],truth["normal"])
            result["fit"]=out.get("fit",{}).get("accepted")
            result["route"]=out.get("route","standard")
        except (ValueError,np.linalg.LinAlgError,cv2.error) as e:
            result["reason"]=str(e)
        yield result


def cases(held):
    kind="test" if held else "learn"
    for i in range(16 if held else 17):
        yield "mosd",EXT/"mOSD"/kind/f"{kind}{i}.pcd"
    seen=set()
    for source in [EXT/"CubeRefine-R-CNN/data"]+([EXT/"parcel3d_sample"] if held else []):
        for p in sorted((source/("validation" if held else "train")).glob("*/annotations.json")):
            if p.parent.name not in seen:
                yield "parcel",p
                seen.add(p.parent.name)


def encode(obj):
    return obj.item() if hasattr(obj,"item") else str(obj)


def run(tag,methods,held=False):
    with (OUT/(tag+".jsonl")).open("x",encoding="utf8") as file:
        def emit(pool,rows):
            for row in rows:
                text=json.dumps(dict(pool=pool,**row),default=encode,allow_nan=False)
                print(text,file=file,flush=True)
                print(pool,row["scene"],row["method"],row.get("reason","ok"),flush=True)
        for pool,path in cases(held):
            if pool=="mosd":emit(pool,mosd(path,methods))
            else:
                try:data,truth=parcel.load(path)
                except (ValueError,KeyError,IndexError,AssertionError) as exc:
                    emit(pool,[dict(scene=path.parent.name,method=m,reason="input:"+str(exc)) for m in methods])
                    continue
                emit(pool,sizes(path.parent.name,data,truth,methods))
        from field import cases as real_cases
        for pool,scene,data,truth in real_cases(ROOT,held):
            if pool=="empty_ref":
                l,r,q,cal=data
                disp,ok,_,wt=joint.canonicalize_pair(q,6,cal["d_cx"],cal["conf_u8"],True)
                rays=pm.rays_for(q.shape,*[cal[k] for k in ("fx","fy","cx","cy")])
                for method,engine in [("v7_old",pm),("v7_new",live)]:
                    row=dict(scene=scene,method=method)
                    try:
                        pl=engine.select_support_plane(rays,disp,ok,wt,cal["fx"]*cal["baseline_mm"])
                        row.update(pitch_deg=float(np.degrees(np.arcsin(abs(pl["n"][2])))),noise_px=pl["noise"])
                    except ValueError as e:row.update(reason=str(e))
                    emit(pool,[row])
            else:emit(pool,sizes(scene,data,truth,methods))


if __name__=="__main__":
    tag=sys.argv[1]
    if not tag.isalnum():raise ValueError("invalid run ID")
    run(tag,["joint_H","v7_old"] if tag=="base" else ["v7_new"])

