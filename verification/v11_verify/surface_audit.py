"""Link an unaltered E99 slot to a currently visible model and assess first hits.

Synthetic development chain only. Frontier, packet coordinates and the matching
cores were simulated separately. No timing conclusion spans their boundaries.
A burst's last observation is not an independent tracking exposure.
"""
import argparse
import re
import time
from pathlib import Path
from collections import Counter
from surface_frontiers import (CAM, RESULTS, ROOT, np, cv2, sha, get, store, require, stamp,
    snapshot, capacity, pixels, rig, checked, base, resolve, trial_path, xyz)
from geometry_v11 import measure
from geometry_v11.studio import tracking, automatic, surface_slot, inspection
from geometry_v11.optics import native


def source(report,folder):
    require(re.fullmatch(r"surface_rtl_\d{8}_\d{6}_\d{6}\.json",report),"receipt")
    path=RESULTS/report
    require(path.resolve()==path,"redirect")
    a=get(path)
    require(a["input"]==folder.name and not a["sample"] and a["development"] and
        a["synthetic"] and not a["physical"] and a["source"]==snapshot(a["assembly"],folder),"run")
    items=base.table(folder)
    require([(r["index"],r["exposure"]) for r in a["rows"]]==list(items),"frame range")
    traces={}
    for k,r in zip(items,a["rows"]):
        shots=r["samples"]
        require(r["input"]==items[k]["codes"] and len(shots)==8 and
            all(s["frame"]==j for j,s in enumerate(shots)),"packet indices")
        traces[k]=shots
    return traces,items


def code(report,folder):
    files=(Path(__file__),Path(tracking.__file__),Path(surface_slot.__file__),
           Path(inspection.__file__),Path(base.__file__),Path(automatic.__file__))
    return dict(report=report,sign=sha(RESULTS/report),scene=base.versions(folder),
            extras={v.name:sha(v) for v in files})


def locate(f,model,receipt,kind):
    if model is None:
        return dict(reason="no_model")
    buf=checked(f,receipt["payload"])
    start=time.perf_counter()
    try:
        rec=surface_slot.choose(f["disp_q"],f["conf"],buf,CAM,model["corners"])
        return dict(kind=kind,slot=rec,center=model["xyz"],
                    ms=round((time.perf_counter()-start)*1000.,4))
    except measure.NUMERIC as exc:
        return dict(kind=kind,reason=str(exc)[:64])


def predict_group(frames,hw,tracker,engine,start_id):
    estimates=[]
    failures=votes=0
    for j,(f,chip) in enumerate(zip(frames,hw,strict=True)):
        seed=chip["found"][0] if chip["found"] else None
        # The public CCL interface exposes only the selected component.
        meta=dict(cam=CAM,hw=seed,dt=0.,dim=False,dark=False,loc_ok=True,loc_error=False,
            frame=dict(id=j+start_id,tick=str((j+start_id)*900000),epoch=99,cal=0,generation=1),
            rx_generation=1)
        data=measure.planes(f)
        plane=tracker.update(meta,data)
        obj=plane.get("plane") if plane["stable"] else None
        kind="plane"
        if engine is not None:
            try:
                updated=engine.update(data[:2],*data[2:])
                failures=0
                votes+=1
                if votes>=2:
                    obj,kind=updated,"box"
            except measure.NUMERIC as exc:
                votes=0
                failures+=1
                if failures>=3 or str(exc) in ("different_surface","changed_surface"):
                    engine=None
        estimates.append(locate(f,obj,chip,kind))
    return estimates


def predict(folder,report):
    require(native.connect(),"native")
    traces,items=source(report,folder)
    before=code(report,folder)
    out=[]
    for i in range(rig.SIZE):
        capacity()
        frames=pixels(folder,i,0,items[i,0])
        hw=traces[i,0]
        track=tracking.Tracker()
        cold=predict_group(frames,hw,track,None,1)
        seed,summary=base.one(frames,CAM)
        try:solid,log=inspection.reconstruct(frames,CAM)
        except measure.NUMERIC:solid=None
        last=locate(frames[-1],solid,hw[-1],"box")
        warm=[]
        if (i,1) in items:
            future=pixels(folder,i,1,items[i,1])
            warm=predict_group(future,traces[i,1],track,seed,9)
        out.append(dict(id=i,cold=cold,stationary=last,future=warm,initialized=seed is not None))
        if len(out)%8==0:
            print("solved",len(out),flush=True)
    require(code(report,folder)==before,"source drift")
    dest=RESULTS/("surface_models_"+stamp()+".json")
    print(dest.name,store(dest,dict(source=before,records=out,development=True,physical=False)),flush=True)
    return dest.name


def front(world,uv):
    """First contact with the analytical solid along a LEFT rectified ray."""
    ray=np.array([(uv[0]-CAM["cx"])/CAM["fx"],(uv[1]-CAM["cy"])/CAM["fy"],1.])
    axis=world["axes"]
    metric=axis.T/np.sum(axis*axis,axis=1)
    start=-world["position"]@metric
    direction=ray@metric
    if min(abs(direction))<1.e-12:
        direction=np.where(abs(direction)<1.e-12,1.e-12,direction)
    sides=np.stack([-start/direction,(1.-start)/direction])
    entry=sides.min(0)
    z=float(entry.max())
    floor=world["high"]/max(1.e-6,float(-ray@world["up"]))
    if not 0.<z<min(5200.,floor) or z>sides.max(0).min():
        return None
    k=int(entry.argmax())
    right=np.array([CAM["baseline_mm"],0.,0.])
    side=axis[k] if direction[k]<0. else -axis[k]
    point=ray*z
    if (right-point)@side<=0.:
        return None
    uv2=[uv[0]-CAM["fx"]*CAM["baseline_mm"]/z,uv[1]-world["ypx"]]
    if not(0.<=uv2[0]<640. and 0.<=uv2[1]<480.):
        return None
    return point


def ray_errors(world,entry):
    p=entry["slot"]
    obs=np.asarray(p["xyz_mm"])
    ideal=front(world,p["uv"])
    if ideal is None:return None
    z=ideal[2]
    return [float(np.linalg.norm(obs-ideal)),float(100.*abs(obs[2]-z)/z),
            float(abs(p["q6"]/64.-CAM["fx"]*CAM["baseline_mm"]/z))]


def compare_point(world,chip):
    """Classify proposals by projection onto the true visible object.

    A CCL centroid is a first moment, not a point on a surface. It is not
    required to be equal to the analytical depth on that ray.
    """
    pt=np.array([chip["x_mm"],chip["y_mm"],chip["z_mm"]])
    uv=pt[:2]*CAM["fx"]/pt[2]+[CAM["cx"],CAM["cy"]]
    hit=front(world,uv) is not None
    near=bool(np.max(abs((pt-world["center"])@np.linalg.inv(world["axes"])))<=.5)
    return hit,near


def error_stats(data):
    if not data:return {}
    a=np.asarray(data)
    return {k:np.atleast_1d(v).tolist() for k,v in zip(("median","p95","max"),
            np.percentile(a,[50,95,100],axis=0))}


def counts(groups):
    stats=Counter()
    stats["sequences"]=len(groups)
    errors,centers,ms=[],[],[]
    reasons=Counter()
    for w,series in groups:
        present=0
        for v in series:
            stats["frames"]+=1
            if "kind" in v:stats[v["kind"]]+=1
            if "slot" not in v:
                reasons[v["reason"]]+=1
                continue
            present+=1
            stats["published"]+=1
            ms.append(v["ms"])
            if w["positive"]:
                q=ray_errors(w,v)
                if q is None:stats["wrong_ray"]+=1
                else:
                    errors.append(q)
                    stats["hits"]+=1
                    if q[1] < 1.:stats["within1"]+=1
                if v["kind"]=="box":
                    centers.append(float(np.linalg.norm(v["center"]-w["center"])))
            else:
                stats["negative_"+w["mode"]]+=1
        if present:stats["responded"]+=1
    return dict(totals=dict(stats),miss=dict(reasons),observed_xyz_mm_z_pct_disp_px=error_stats(errors),
            box_center_mm=error_stats(centers),processing_ms=error_stats(ms))


def proposals(pack):
    ctr=Counter()
    for w,seq in pack:
        ctr["groups"]+=1
        for s in seq:
            ctr["frames"]+=1
            if not s["found"]:continue
            ctr["proposed"]+=1
            if w["positive"]:
                data=[compare_point(w,e) for e in s["found"]]
                ctr["top1_hit"]+=int(data[0][0])
                ctr["top1_inside"]+=int(data[0][1])
                ctr["any_hit"]+=int(any(d[0] for d in data))
                ctr["any_inside"]+=int(any(d[1] for d in data))
            else:
                ctr["negative_"+w["mode"]]+=1
    return dict(ctr)


def score(folder,report,name):
    require(re.fullmatch(r"surface_models_\d{8}_\d{6}_\d{6}\.json",name),"run name")
    d=RESULTS/name
    result=get(d)
    require(result["source"]==code(report,folder) and result["development"] and
            not result["physical"] and [r["id"] for r in result["records"]]==list(range(rig.SIZE)),
            "not the same run")
    traces,_=source(report,folder)
    groups=[]
    for r in result["records"]:
        i=r["id"]
        w=rig.world(i)
        require(len(r["cold"])==8 and len(r["future"])==(8 if w["positive"] else 0),"missing")
        groups.append((w,r,traces[i,0]))
    metrics={}
    for label,frames in (("positive",groups[:rig.N]),("control",groups[rig.N:])):
        metrics[label]={"chip":proposals([(w,seq) for w,_,seq in frames])}
        for key in ("cold","stationary","future"):
            if label=="control" and key=="future":continue
            metrics[label][key]=counts([(w,[r[key]] if key=="stationary" else r[key])
                                        for w,r,_ in frames])
        print(label,metrics[label]["chip"])
        for key,vals in metrics[label].items():
            if key!="chip":print(key,vals["totals"],vals["observed_xyz_mm_z_pct_disp_px"])
    metrics["fresh_by_band"]={str(z):counts([(w,r["future"]) for w,r,_ in groups[:rig.N] if
                       w["band"]==n]) for n,z in enumerate(rig.RANGE)}
    metrics["chip_future"]=proposals([(w,traces[r["id"],1]) for w,r,_ in groups[:rig.N]])
    dest=RESULTS/("surface_score_"+stamp()+".json")
    print(dest.name,store(dest,dict(summary=metrics,source=name,digest=sha(d),report=report,
          synthetic=True,physical=False)),flush=True)


if __name__=="__main__":
    arg=argparse.ArgumentParser()
    arg.add_argument("build")
    arg.add_argument("run")
    arg.add_argument("report")
    arg.add_argument("--score")
    a=arg.parse_args()
    cv2.setNumThreads(1)
    d=resolve(trial_path(a.build),a.run)
    score(d,a.report,a.score or predict(d,a.report))
