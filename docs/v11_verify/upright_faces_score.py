"""Score the live marker hierarchy at upright planar surfaces, not cuboids."""
import argparse
import time
import zlib
from collections import Counter
from pathlib import Path
import upright_trial as test
import upright_rig as rig
import surface_audit as assess
from dev_pixels import np,cv2,require,sha,get,stamp,store,RESULTS
from geometry_v11 import measure
from geometry_v11.studio import tracking,cargo_points,cargo_edges,cargo_voter
from geometry_v11.studio import patch_witness,surface_slot,surface_stage
from geometry_v11.field_lab import panel
from geometry_v11.quality import cloud_profile as cloud


def versions():
    files=[Path(__file__),cargo_points.SOURCE,cargo_points.SO]
    files.extend(Path(k.__file__) for k in [measure,tracking,cargo_points,cargo_edges,cargo_voter,cloud,
        patch_witness,surface_slot,surface_stage,panel,assess])
    return {p.name:sha(p) for p in files}


def predict(folder,bank):
    require(cargo_points.connect(),"cargo required")
    before=versions()
    rows=[]
    for i,entry in enumerate(bank):
        if not i%4:test.capacity()
        views=test.pixels(folder,i,0,entry)
        detector=tracking.Tracker()
        marker=surface_stage.Marker()
        records=[]
        for j,(f,h) in enumerate(zip(views,entry["records"],strict=True)):
            raw=test.rtl.checked(f,h["payload"])
            seed=h["found"][0] if h["found"] else None
            # A functional simulation. No live envelope is created here.
            meta=dict(cam=rig.CAM,hw=seed,dt=0.,dim=False,dark=False,loc_ok=True,loc_error=False,
                      frame=dict(id=j,tick=str(j*900000),epoch=99,cal=0,generation=1),rx_generation=1)
            data=measure.planes(f)
            t=time.perf_counter()
            p=detector.update(meta,data)
            result=dict(proposal=seed,reason=p["reason"])
            if p["stable"]:
                marker.reset()
                plane=p["plane"]
                result["plane"]=dict(observed=plane["observed"],xyz=plane["xyz"])
                try:
                    point=surface_slot.choose(data[2],data[3],raw,rig.CAM,plane["corners"])
                    result.update(slot=point,source="plane")
                except measure.NUMERIC as exc:result["reason"]=str(exc)[:64]
            else:
                r=marker.candidates(raw,zlib.crc32(raw),meta,data)
                if r["available"]:
                    result.update(slot=r["record"],source=r["source"])
                else:result["reason"]=r["reason"]
            result["host_ms"]=1000.*(time.perf_counter()-t)
            records.append(result)
        rows.append(dict(index=i,observations=records))
        if len(rows)%4==0:print(len(rows),flush=True)
    require(before==versions(),"source changed")
    f=RESULTS/("upright_predictions_"+stamp()+".json")
    digest=store(f,dict(software=before,rows=rows,source=folder.name,seal=sha(folder/"index.json"),
                     physical=False,synthetic=True))
    print(f.name,digest,flush=True)
    return f,digest


def exact(s,uv):
    z,x,y=rig.face(s,0,np.asarray(uv,dtype=float))
    w,h=s["wh"]
    if abs(x)>.5*w or abs(y)>.5*h:return None
    return float(z)


def verify(folder,f,digest):
    record=get(f)
    require(sha(f)==digest and record["software"]==versions() and record["source"]==folder.name and
        record["seal"]==sha(folder/"index.json") and not record["physical"] and record["synthetic"]
        and [v["index"] for v in record["rows"]]==list(range(rig.TOTAL)),"coverage")
    groups=[Counter() for _ in range(2)]
    errors,face_errors,labels,computes=[],[],[],[]
    for i,sample in enumerate(record["rows"]):
        scene=rig.world(i)
        pos=i<rig.N
        counts=groups[int(not pos)]
        rows=sample["observations"]
        require(len(rows)==8,"burst")
        active=Counter()
        for r in rows:
            computes.append(r["host_ms"])
            active["frames"]+=1
            if r["proposal"]:active["proposal"]+=1
            if r.get("plane"):
                active["planes"]+=1
                if pos:
                    ratio=np.asarray(r["plane"]["observed"])/scene["wh"]
                    gain=r["plane"]["xyz"][2]/scene["center"][2]
                    face_errors.append((100.*abs(np.r_[ratio,gain]-1.)).tolist())
            if "slot" not in r:continue
            key=r["source"]
            active[key]+=1
            if not pos:
                active[scene["mode"]]+=1
                continue
            ideal=exact(scene,r["slot"]["uv"])
            if ideal is None:
                active["outside"]+=1
                continue
            active["hits"]+=1
            err=abs(100.*(r["slot"]["xyz_mm"][2]/ideal-1.))
            errors.append(err)
            active["within_1"]+=int(err<1.)
        for kind in ("hits","planes","proposal","outside","patch","standing",scene["mode"]):
            active[kind+"_groups"]+=int(active[kind]>0)
        counts.update(active)
        labels.append(dict(index=i,mode=scene["mode"],counts=dict(active)))
    summary=dict(positive=dict(groups[0]),negative=dict(groups[1]),z_pct=assess.error_stats(errors),
        width_height_center_z_pct=assess.error_stats(face_errors),time_ms=assess.error_stats(computes))
    dest=RESULTS/("upright_output_"+stamp()+".json")
    print(dest.name,store(dest,dict(summary=summary,input=f.name,digest=digest,rows=labels)))
    print(summary)


if __name__=="__main__":
    arg=argparse.ArgumentParser()
    arg.add_argument("model")
    arg.add_argument("run")
    arg.add_argument("sha")
    p=arg.parse_args()
    cv2.setNumThreads(1)
    d,entries=test.source(test.trial_path(p.model),p.run,p.sha)
    verify(d,*predict(d,entries))
