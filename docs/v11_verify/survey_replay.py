"""Deterministic E99 tracking study using delayed proposals.

Consume each exposure exactly once. The delay is a chosen number of frames,
not a timing or throughput measurement. Only a previously sealed box may
override a current plane, and only on the same exposure. No UDP, no GUI.
"""
import argparse
from collections import Counter
from pathlib import Path
import re
import zlib
import surface_union as combined
import upright_faces_score as cards
import contact_trial as contact
from dev_pixels import cv2,np,require,stamp,sha,get,store,RESULTS
from geometry_v11 import measure
from geometry_v11.studio import survey, surface_slot, chart_contact, chart_parts, chart_envelope
from surface_frontiers import (rig, CAM, checked, capacity, resolve,
                               trial_path, pixels)
from surface_union import corridor as dev, corridor_xyz, audit


def versions():
    deps=[Path(m.__file__) for m in (combined,cards,survey,survey.chart_sample,
              survey.chart_search,survey.chart_refresh,survey.chart_refresh.chart_steps,
              survey.chart_span,survey.chart_crossing,survey.chart_span.chart_obstruction,chart_contact,chart_parts,chart_envelope,cards.rig,cards.test,contact,contact.rig)]
    return dev.db.versions([Path(__file__),*deps,*combined.gate.files(),
            *combined.EXTRA,Path(survey.tracking.__file__),Path(dev.axes.__file__),
            Path(dev.registry.__file__),Path(measure.__file__)])


class Replay:
    def __init__(self,frames,cam):
        self.panel=survey.Proposals(background=False)
        self.locator=survey.Locator(self.panel)
        self.cam=cam
        self.delay=frames
        self.pending=None
        self.readings=[]

    def advance(self, data, wire, header, box=None):
        j=len(self.readings)
        cam=self.cam
        seed=header["found"][0] if header["found"] else None
        meta=dict(hw=seed,cam=cam,frame=dict(id=j+1,tick=str((j+1)*900000),
                  cal=0,epoch=99,generation=1),rx_generation=1,dim=False,dark=False,
                  dt=0.,loc_ok=True,loc_error=False)
        when=survey.stamp(meta)
        active=self.panel
        if self.pending:
            trial,then,token=self.pending
            age=survey.intervals(when,then)
            require(age is not None and age<=self.delay,"wrong clock")
            if age==self.delay:
                active.offer(trial,then,token,when)
                self.pending=None
        spacing=survey.intervals(when,active.launch)
        if not self.pending and seed and (not spacing or spacing>=(10 if active.anchor else 4)):
            trial,_=survey.acquire(data,cam,seed)
            self.pending=trial,when,active.token
            active.launch=when
        face=active.update(meta,data)
        r=dict(plane_reason=face["reason"],proposal=bool(seed))
        self.readings.append(r)
        if box and box.get("kind")=="box":
            self.locator.reset()
            if "slot" in box:
                r.update(origin="box",slot=box["slot"])
            else:r["reason"]=box["reason"]
        elif face["stable"]:
            self.locator.reset()
            p=face["plane"]
            r.update(face=dict(observed=p["observed"],xyz=p["xyz"]))
            try:
                rec=surface_slot.choose(data[2],data[3],wire,cam,p["corners"])
                r.update(origin="plane",slot=rec)
            except measure.NUMERIC as ex:r["reason"]=str(ex)[:64]
        else:
            result=self.locator.candidates(wire,zlib.crc32(wire),meta,data)
            if result["available"]:
                r.update(origin=result["source"],slot=result["record"])
                if "rim" in result:r["rim"]=result["rim"]["edge"]
            else:r["reason"]=result["reason"]

    def finish(self):
        p=self.panel
        p.close()
        return dict(shots=self.readings,methods=dict(p.stats),faults=dict(p.faults))


def field(argv,delay):
    headers=corridor_xyz.verified(*argv)
    results={}
    for key,raw,cam,_,prior in dev.registry.inputs():
        rebuilt=Replay(delay,cam)
        record=headers[key]
        require(record["sensor_sha256"]==prior["sensor_sha256"] and
                len(record["samples"])==8,"different observations")
        for j,f in enumerate(raw):
            q,c=f["disp_q"],f["conf"]
            conf=(c&254)|dev.axes.reference(q,c).astype(np.uint8)
            data=tuple(np.ascontiguousarray(k) for k in (f["left"],f["right"],q,conf))
            packet=dev.cloud.reference(q,conf,dev.cloud.coefficients(cam)).tobytes()
            header=record["samples"][j]
            require(corridor_xyz.rtl.digest(packet)==header["payload"],"wrong E99 reproduction")
            rebuilt.advance(data,packet,header)
        results[key]=dict(rebuilt.finish(),sensor_sha256=prior["sensor_sha256"])
        if len(results)%5==0:print("office",len(results),flush=True)
    require(len(results)==27,"roster")
    return results


def stereo(argv,delay):
    folder=resolve(trial_path(argv[0]),argv[1])
    report,name,seal=argv[2:]
    require(re.fullmatch(r"surface_models_\d{8}_\d{6}_\d{6}\.json",name),"predecessor")
    model=RESULTS/name
    require(model.resolve()==model and sha(model)==seal,"model receipt")
    traces,items=audit.source(report,folder)
    parent=get(model)
    require(audit.code(report,folder)==parent["source"] and parent["development"] and
        not parent["physical"] and [v["id"] for v in parent["records"]]==list(range(rig.SIZE)),
        "scope or model mismatch")
    records=[]
    for i,r in enumerate(parent["records"]):
        rebuilt=Replay(delay,CAM)
        for k in (0,1):
            if (i,k) not in items:continue
            if not i%4:capacity()
            frames=pixels(folder,i,k,items[i,k])
            priors=r["cold" if not k else "future"]
            for f,h,b in zip(frames,traces[i,k],priors,strict=True):
                rebuilt.advance(measure.planes(f),checked(f,h["payload"]),h,b)
        records.append(dict(index=i,**rebuilt.finish()))
        if len(records)%8==0:print("stereo",len(records),flush=True)
    return records


def upright(argv,delay,source=cards.test.source):
    folder,entries=source(trial_path(argv[0]),*argv[1:])
    records=[]
    for i,d in enumerate(entries):
        if not i%6:capacity()
        rebuilt=Replay(delay,cards.rig.CAM)
        frames=pixels(folder,i,0,d)
        for f,h in zip(frames,d["records"],strict=True):
            rebuilt.advance(measure.planes(f),checked(f,h["payload"]),h)
        records.append(dict(index=i,**rebuilt.finish()))
        if len(records)%6==0:print("upright",len(records),flush=True)
    return records


def score_field(records):
    from joint_score import sealed
    a,b,_,_,empty,_=sealed(dev.db.JOINT_PRED)
    ref=dev.db.path(dev.ground_history.FIT)
    require(sha(ref)==dev.ground_history.DIGEST,"ref")
    models=get(ref)["rows"]
    require(set(models)==set(a)==set(records),"roster")
    stats=Counter()
    for key,r in records.items():
        model=models[key]["review"]
        require(len(r["shots"])==8 and r["sensor_sha256"]==a[key]["sensor_sha256"]
                ==models[key]["sensor_sha256"],"source")
        role="blank" if key in empty else "early" if key in b else "measured"
        total=0
        for shot in r["shots"]:
            if "slot" not in shot:continue
            total+=1
            stats[shot["origin"]]+=1
            verdict=dev.mark_bench.compare(shot["slot"],model)
            if verdict["available"]:
                stats["paired"]+=1
                stats["inside"]+=int(verdict["inside"])
        stats[role]+=total
        stats[role+"_groups"]+=int(total>0)
    return dict(counts=dict(stats))


def contact_depth(world,uv):
    a=contact.rig.CAM
    ray=np.array([(uv[0]-a["cx"])/a["fx"],(uv[1]-a["cy"])/a["fy"],1.])
    z=world["ctr"]@world["normal"]/(ray@world["normal"])
    relative=z*ray-world["ctr"]
    extent=np.abs(relative@np.column_stack((world["across"],world["down"])))
    return float(z) if np.all(extent<=world["wh"]*.5) else None


def score_generated(records,mode):
    flat=mode in ("upright","contact")
    fixture=contact.rig if mode=="contact" else cards.rig
    stats=Counter()
    position=[]
    dimensions=[]
    first=[]
    require(len(records)==(fixture.TOTAL if flat else rig.SIZE),"number of subjects")
    for i,r in enumerate(records):
        if flat:
            world=fixture.plan(i) if mode=="contact" else fixture.world(i)
            target=i<fixture.N
        else:
            world=rig.world(i)
            target=world["positive"]
        require(r["index"]==i and len(r["shots"])==(8 if flat or not target else 16),"scope")
        detected,located,reported=False,False,False
        for j,s in enumerate(r["shots"]):
            if "face" in s:
                if target:
                    stats["planes"]+=1
                    detected=True
                    if flat:
                        m=s["face"]
                        q=np.r_[m["observed"]/world["wh"],m["xyz"][2]/world["ctr" if mode=="contact" else "center"][2]]
                        dimensions.append((100.*abs(q-1.)).tolist())
                else:
                    stats[world["mode"]+"_face"]+=1
            if "slot" not in s:continue
            if not target:
                stats[world["mode"]]+=1
                stats["controls"]+=1
                continue
            reported=True
            stats[s["origin"]]+=1
            stats["reports"]+=1
            stats["initial" if j<8 else "later"]+=1
            if flat:
                rec=s["slot"]
                ideal=(contact_depth if mode=="contact" else cards.exact)(world,rec["uv"])
                dz=100.*abs(rec["xyz_mm"][2]/ideal-1.) if ideal else None
            else:
                err=audit.ray_errors(world,s)
                dz=err[1] if err is not None else None
            if dz is None:stats["outside"]+=1
            else:
                stats["on_target"]+=1
                if not located:first.append(j+1)
                located=True
                position.append(dz)
                for n in (1,3):stats["within_"+str(n)]+=int(dz<n)
        stats["visible_groups"]+=int(detected)
        stats["groups"]+=int(located)
        stats["reported_groups"]+=int(reported)
    return dict(counts=dict(stats),abs_z_pct=audit.error_stats(position),
             first=audit.error_stats(first),abs_wh_z_pct=audit.error_stats(dimensions))


def run(mode,argv,delay):
    start=versions()
    if mode=="contact":records=upright(argv,delay,source=contact.source)
    else:records={"field":field,"rig":stereo,"upright":upright}[mode](argv,delay)
    require(versions()==start,"software changed during replay")
    out=RESULTS/("survey_predictions_"+stamp()+".json")
    digest=store(out,dict(mode=mode,inputs=argv,development=True,physical_xyz=False,
        synthetic=mode!="field",delay_frames=delay,records=records,software=start))
    print(out.name,digest,flush=True)
    profile(out.name,digest)


def profile(name,digest):
    require(re.fullmatch(r"survey_predictions_\d{8}_\d{6}_\d{6}\.json",name),"name")
    target=RESULTS/name
    require(target.resolve()==target and sha(target)==digest,"changed")
    a=get(target)
    mode=a["mode"]
    require(a["software"]==versions() and a["development"] and not a["physical_xyz"] and
        a["synthetic"]==(mode!="field"),"source")
    stats=score_field(a["records"]) if mode=="field" else score_generated(a["records"],mode)
    print(stats)
    name=RESULTS/("survey_scores_"+stamp()+".json")
    print(name.name,store(name,dict(summary=stats,input=target.name,sha=digest,
          delay=a["delay_frames"],physical_xyz=False,mode=mode)))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    options=parser.add_mutually_exclusive_group(required=True)
    options.add_argument("--field",nargs=2)
    options.add_argument("--rig",nargs=5)
    options.add_argument("--upright",nargs=3)
    options.add_argument("--contact",nargs=3)
    options.add_argument("--score",nargs=2)
    parser.add_argument("--delay",choices=(1,2,4),type=int,default=2)
    opts=parser.parse_args()
    cv2.setNumThreads(1)
    if opts.score:profile(*opts.score)
    else:
        for k in ("field","rig","upright","contact"):
            if getattr(opts,k):run(k,getattr(opts,k),opts.delay)
