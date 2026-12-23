"""Evaluate optical and temporal gates on predeclared groups, retaining every miss."""
from pathlib import Path
from collections import Counter
import argparse
import re
import time
import cargo_corridor as dev
import cargo_cases as generated
from dev_pixels import np,cv2,sha,require,get,store,stamp,RESULTS
from geometry_v11 import measure
from geometry_v11.studio import cargo_edges, cargo_voter
from surface_frontiers import (rig,checked,capacity,resolve,trial_path,pixels,CAM)
from surface_audit import source, ray_errors, error_stats

POLICY=("proposal","outline","paired","stable","confirmed","conservative")


def watch(tracker,f,cam,r,j):
    now=time.perf_counter()
    data=tuple(f[k] for k in measure.PLANES)
    q=tracker.witness(r,data,cam,j,j*900000,0)
    policies=list(cargo_voter.release(q))
    return dict(release=policies,verify_ms=1000.*(time.perf_counter()-now),
                vote=q.get("votes",0),proof=q.get("edges",[]),slot=q.get("record"))


def trace():
    return {k.name:sha(k) for k in [Path(__file__),Path(cargo_edges.__file__),Path(cargo_voter.__file__)]}


def files():
    return [*generated.files(),Path(__file__),Path(dev.__file__),Path(cargo_edges.__file__),
            Path(cargo_voter.__file__)]


def corridor():
    from joint_score import sealed
    db=dev.db
    v0=db.versions(files())
    frames={}
    for key,raw,cam,bank,prior in dev.registry.inputs():
        tracker=cargo_voter.Support()
        shots=[]
        for j,f in enumerate(raw):
            r=dev.observe(f,cam)
            shots.append(watch(tracker,f,cam,r,j))
        frames[key]=dict(samples=shots,sensor_sha256=prior["sensor_sha256"])
        if len(frames)%5==0:print(len(frames),flush=True)
    require(len(frames)==27 and v0==db.versions(files()),"scope")
    out=db.path("point_gate_"+stamp()+".json")
    digest=store(out,dict(software=v0,rows=frames,development_only=True,
                      blind_opened=False,hardware_xyz=False))
    print(out.name,digest,flush=True)
    # Join the previously verified models only after sealing all gate decisions.
    a,early,groups,_,empty,_=sealed(db.JOINT_PRED)
    ref=db.path(dev.ground_history.FIT)
    require(sha(ref)==dev.ground_history.DIGEST and sha(out)==digest,"model seal")
    models=get(ref)["rows"]
    records=get(out)["rows"]
    require(set(records)==set(a)==set(models),"roster mismatch")
    results={}
    for tag in POLICY:
        totals=Counter()
        times=[]
        for key,record in records.items():
            require(a[key]["sensor_sha256"]==record["sensor_sha256"]==models[key]["sensor_sha256"],
                 "development mismatch")
            role="blank" if key in empty else "early" if key in early else "measured"
            box=models[key]["review"]
            responded=0
            for s in record["samples"]:
                if tag not in s["release"]:continue
                times.append(s["verify_ms"])
                responded+=1
                result=dev.mark_bench.compare(s["slot"],box)
                if result["available"]:
                    totals["common"]+=1
                    totals["inside"]+=int(result["inside"])
            totals[role]+=responded
            totals[role+"_groups"]+=int(responded>0)
        print(tag,dict(totals))
        results[tag]=dict(totals=totals,ms=error_stats(times))
    p=db.path("point_gate_review_"+stamp()+".json")
    print(p.name,store(p,dict(summary=results,receipt=out.name,digest=digest,
        reference=dev.ground_history.DIGEST,accuracy_verified=False)))


def simulated(folder,report):
    traces,entries=source(report,folder)
    initial=dict(method=trace(),parent=generated.sources(folder,report))
    records=[]
    for i in range(rig.SIZE):
        tracker=cargo_voter.Support()
        series=[]
        for k in (0,1):
            if (i,k) not in entries:continue
            if i%4==0:capacity()
            raw=pixels(folder,i,k,entries[i,k])
            samples=[]
            for j,(f,row) in enumerate(zip(raw,traces[i,k],strict=True)):
                buf=checked(f,row["payload"])
                r=generated.one(f["disp_q"],f["conf"],buf)
                samples.append(dict(watch(tracker,f,CAM,r,j+k*8),ms=r["ms"],metrics=row["payload"]))
            series.append(samples)
        records.append(dict(index=i,series=series))
        if len(records)%8==0:print(len(records),flush=True)
    require(initial==dict(method=trace(),parent=generated.sources(folder,report)),"version drift")
    p=RESULTS/("point_gate_sim_"+stamp()+".json")
    sig=store(p,dict(software=initial,records=records,development=True,physical=False))
    print(p.name,sig,flush=True)
    active=get(p)["records"]
    require(sha(p)==sig and len(active)==rig.SIZE and all(
             r["index"]==i and sum(len(x) for x in r["series"])==(16 if i<rig.N else 8)
             for i,r in enumerate(active)),"missing record")
    summary={}
    for tag in POLICY:
        totals=Counter()
        errors=[]
        delay=[]
        costs=[]
        for i,r in enumerate(active):
            word=rig.world(i)
            seen=0
            first=0
            for k,series in enumerate(r["series"]):
                for j,s in enumerate(series):
                    costs.append(s["ms"]+s["verify_ms"])
                    if tag not in s["release"]:continue
                    if word["positive"]:
                        if seen==0:first=j+8*k+1
                        seen+=1
                        totals["cold" if k==0 else "next"]+=1
                        e=ray_errors(word,s)
                        if e is None:totals["outside"]+=1
                        else:
                            totals["hits"]+=1
                            totals["within_1"]+=int(e[1]<1.)
                            totals["within_3"]+=int(e[1]<3.)
                            errors.append(e)
                    else:totals[word["mode"]]+=1
            if seen:
                totals["groups"]+=1
                delay.append(first)
        print(tag,dict(totals),error_stats(errors).get("p95"))
        summary[tag]=dict(totals=totals,xyz_z_pct_disp_px=error_stats(errors),
                       first_frame=error_stats(delay),analysis_ms=error_stats(costs))
    dest=RESULTS/("point_gate_check_"+stamp()+".json")
    print(dest.name,store(dest,dict(summary=summary,receipt=p.name,source=sig,
        synthetic=True,physical=False)))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    mode=parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--corridor",action="store_true")
    mode.add_argument("--rig",nargs=3,metavar=("BUILD","RUN","RTL"))
    a=parser.parse_args()
    cv2.setNumThreads(1)
    if a.corridor:corridor()
    else:simulated(resolve(trial_path(a.rig[0]),a.rig[1]),a.rig[2])
