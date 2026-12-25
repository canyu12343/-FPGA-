"""Evaluate complementary location on the same exposures, without summing independent successes.

A plane or box takes priority and vetoes other proposals, even on a failure.
On real E97 development data neither the CCL header nor later frames for
tracking are available. Evaluate 8-frame acquisition using RTL-replayed CCL.
"""
import argparse
from pathlib import Path
from collections import Counter
import re
import time
import zlib
import corridor_xyz
from geometry_v11.studio import surface_stage,patch_witness
import numpy as np
import cargo_gate as gate
import cargo_corridor as corridor
import surface_audit as audit
from surface_frontiers import CAM,rig,checked,pixels,trial_path,capacity,resolve,RESULTS
from dev_pixels import cv2,require,stamp,sha,store,get
from geometry_v11 import measure
from geometry_v11.studio import cargo_voter as voter,tracking
from geometry_v11.optics import native

OPTIONS=("model","confirmed","conservative","trial")
EXTRA=[Path(m.__file__) for m in (surface_stage,patch_witness,patch_witness.panel,corridor_xyz)]


def merge(listener,module,f,cam,buf,j,model,seed):
    if model.get("reason")!="no_model":
        listener.reset()
        module.reset()
        if "slot" in model:
            return {k:dict(slot=model["slot"],origin=model["kind"]) for k in OPTIONS}
        return {"miss":model["reason"]}
    core=gate.generated.one(f["disp_q"],f["conf"],buf,cam)
    data=tuple(f[k] for k in measure.PLANES)
    t=listener.witness(core,data,cam,j,j*900000,1)
    names=[k for k in voter.release(t) if k in OPTIONS]
    options={k:dict(slot=t["record"],origin="standing") for k in names}
    meta=dict(hw=seed,cam=cam,frame=dict(id=j+1,tick=str((j+1)*900000),
                cal=0,epoch=99,generation=1),rx_generation=1)
    start=time.perf_counter()
    obs=module.candidates(buf,zlib.crc32(buf),meta,data)
    options["candidate_ms"]=1000.*(time.perf_counter()-start)
    if obs["available"]:
        options["trial"]=dict(slot=obs["record"],origin=obs["source"])
    else:options["miss"]=obs["reason"]
    return options


def field_files():
    return corridor.db.versions([Path(__file__),Path(corridor.axes.__file__),
           Path(tracking.__file__),Path(corridor.registry.__file__),*EXTRA,*gate.files()])


def field(name,digest):
    headers=corridor_xyz.verified(name,digest)
    desk=dict(name=name,sha256=digest)
    from joint_score import sealed
    db=corridor.db
    version=field_files()
    require(native.connect(),"native optics")
    results={}
    for key,raw,cam,_,prior in corridor.registry.inputs():
        listener=voter.Support()
        tracker=tracking.Tracker()
        module=surface_stage.Marker()
        record=headers[key]
        require(record["sensor_sha256"]==prior["sensor_sha256"] and
                len(record["samples"])==8,"different observations")
        attempts=[]
        for j,f in enumerate(raw):
            q,c=f["disp_q"],f["conf"]
            conf=(c&254)|corridor.axes.reference(q,c).astype(np.uint8)
            data=tuple(np.ascontiguousarray(k) for k in (f["left"],f["right"],q,conf))
            packet=corridor.cloud.reference(q,conf,corridor.cloud.coefficients(cam)).tobytes()
            header=record["samples"][j]
            require(corridor_xyz.rtl.digest(packet)==header["payload"],"wrong E99 reproduction")
            seed=header["found"][0] if header["found"] else None
            meta=dict(cam=cam,hw=seed,dt=0.,dark=False,dim=False,loc_ok=True,loc_error=False,
                     frame=dict(id=j+1,tick=str((j+1)*900000),epoch=99,cal=0,generation=1),
                     rx_generation=1)
            p=tracker.update(meta,data)
            current=dict(reason="no_model")
            if p["stable"]:
                try:
                    chosen=audit.surface_slot.choose(q,conf,packet,cam,p["plane"]["corners"])
                    current=dict(kind="plane",slot=chosen)
                except measure.NUMERIC as ex:
                    current=dict(kind="plane",reason=str(ex)[:64])
            attempts.append(merge(listener,module,dict(zip(measure.PLANES,data)),cam,packet,j,current,seed))
        results[key]=dict(attempts=attempts,sensor_sha256=prior["sensor_sha256"])
        if len(results)%5==0:print("field",len(results),flush=True)
    require(len(results)==27 and version==field_files(),"field inputs")
    name=db.path("union_trials_"+stamp()+".json")
    digest=store(name,dict(records=results,source=version,physical_xyz=False,replayed=desk,
                 development_only=True,blind_opened=False))
    print(name.name,digest)
    a,b,group,_,empty,_=sealed(db.JOINT_PRED)
    ref=db.path(corridor.ground_history.FIT)
    require(sha(ref)==corridor.ground_history.DIGEST and sha(name)==digest,"seal")
    logs=get(name)["records"]
    models=get(ref)["rows"]
    require(set(models)==set(a)==set(logs),"camera roster")
    summary={}
    for option in OPTIONS:
        totals=Counter()
        for key,r in logs.items():
            model=models[key]["review"]
            require(len(r["attempts"])==8 and
               r["sensor_sha256"]==a[key]["sensor_sha256"]==models[key]["sensor_sha256"],"replay")
            role="blank" if key in empty else "early" if key in b else "measured"
            hits=0
            for frames in r["attempts"]:
                if option not in frames:continue
                shot=frames[option]
                hits+=1
                totals[shot["origin"]]+=1
                comp=corridor.mark_bench.compare(shot["slot"],model)
                if comp["available"]:
                    totals["paired"]+=1
                    totals["inside"]+=int(comp["inside"])
            totals[role]+=hits
            totals[role+"_groups"]+=int(hits>0)
        print(option,dict(totals))
        summary[option]=dict(totals)
    final=db.path("union_desk_"+stamp()+".json")
    print(final.name,store(final,dict(trial=name.name,digest=digest,summary=summary,
                        reference=corridor.ground_history.DIGEST,physical_xyz=False)))


def challenge(folder,report,name,seal):
    require(re.fullmatch(r"surface_models_\d{8}_\d{6}_\d{6}\.json",name),"predecessor")
    model=RESULTS/name
    require(model.resolve()==model and sha(model)==seal,"model receipt")
    traces,items=audit.source(report,folder)
    parent=get(model)
    def sources():
        return dict(model=audit.code(report,folder),receipt=sha(model),
                    fallback=gate.generated.sources(folder,report),edges=gate.trace(),
                    script=sha(Path(__file__)),extras={p.name:sha(p) for p in EXTRA})
    baseline=sources()
    require(baseline["model"]==parent["source"] and parent["development"] and
        not parent["physical"] and [v["id"] for v in parent["records"]]==list(range(rig.SIZE)),
        "scope or model mismatch")
    records=[]
    for i,r in enumerate(parent["records"]):
        listener=voter.Support()
        module=surface_stage.Marker()
        data=[]
        for k in (0,1):
            if (i,k) not in items:continue
            if i%4==0:capacity()
            frames=pixels(folder,i,k,items[i,k])
            primary=r["cold" if not k else "future"]
            for j,(f,h,b) in enumerate(zip(frames,traces[i,k],primary,strict=True)):
                wire=checked(f,h["payload"])
                seed=h["found"][0] if h["found"] else None
                data.append(merge(listener,module,f,CAM,wire,k*8+j,b,seed))
        records.append(dict(index=i,readings=data))
        if len(records)%8==0:print("joined",len(records),flush=True)
    require(baseline==sources(),"versions changed")
    chosen=RESULTS/("union_decisions_"+stamp()+".json")
    digest=store(chosen,dict(sources=baseline,records=records,synthetic=True,physical=False))
    print(chosen.name,digest,flush=True)
    packet=get(chosen)
    require(sha(chosen)==digest and len(packet["records"])==rig.SIZE,"scope")
    results={}
    for option in OPTIONS:
        totals=Counter()
        errors=[]
        first=[]
        for i,r in enumerate(packet["records"]):
            w=rig.world(i)
            seq=r["readings"]
            require(r["index"]==i and len(seq)==(16 if w["positive"] else 8),"frames")
            hit=False
            for j,frames in enumerate(seq):
                if option not in frames:continue
                shot=frames[option]
                if w["positive"]:
                    totals[shot["origin"]]+=1
                    totals["reports"]+=1
                    totals["initial" if j<8 else "later"]+=1
                    err=audit.ray_errors(w,shot)
                    if err is None:
                        totals["wrong_ray"]+=1
                    else:
                        if not hit:first.append(j+1)
                        hit=True
                        errors.append(err)
                        totals["on_target"]+=1
                        totals["within_1"]+=int(err[1]<1.)
                        totals["within_3"]+=int(err[1]<3.)
                else:
                    totals[w["mode"]]+=1
            if hit:totals["groups"]+=1
        stats=audit.error_stats(errors)
        results[option]=dict(summary=dict(totals),xyz_z_abs_pct_disp=stats,first=audit.error_stats(first))
        print(option,dict(totals),stats.get("p95"))
    dest=RESULTS/("union_comparison_"+stamp()+".json")
    print(dest.name,store(dest,dict(results=results,source=chosen.name,digest=digest,
             synthetic=True,physical=False)))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    options=parser.add_mutually_exclusive_group(required=True)
    options.add_argument("--field",nargs=2,metavar=("REPLAY","DIGEST"))
    options.add_argument("--rig",nargs=5,metavar=("BUILD","RUN","RTL","MODEL","DIGEST"))
    a=parser.parse_args()
    cv2.setNumThreads(1)
    if a.field:field(*a.field)
    else:challenge(resolve(trial_path(a.rig[0]),a.rig[1]),*a.rig[2:])
