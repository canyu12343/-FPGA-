"""Synthetic development diagnostics. Independent renderer labels after sealing."""
from pathlib import Path
import re
import argparse
from dev_pixels import np,cv2,require,sha,stamp,store,get,ROOT,RESULTS
from geometry_v11 import burst,measure,field_corner,panels
from geometry_v11.optics import native,support
from geometry_v11.joint import lines
from handling_rig_score import table,versions
from handling_trial import capacity,rig,trial_path,resolve
from room_verify import pixels
import target_zone


def locate(raw,cam):
    ev=native.Evidence(raw)
    motion=burst.check([(f["raw_left"].copy(),f["raw_right"].copy()) for f in raw])
    chart,info=support.fit(ev,cam,motion)
    zones=target_zone.search(chart,ev.observed,info["sigma_px"])
    return ev,chart,info,zones


def extract(raw,cam):
    try:
        ev,c,info,objects=locate(raw,cam)
    except measure.NUMERIC as exc:
        return dict(reason=str(exc)[:82])
    return dict(normal=c.n.tolist(),floor=c.h,noise=info["sigma_px"],
                regions=[v.stats() for v in objects[:3]])


def version(folder):
    return dict(source=sha(Path(__file__)),operator=sha(Path(target_zone.__file__)),
                upstream=versions(folder))


def predict(folder):
    index=table(folder)
    rows=[]
    proof=version(folder)
    cv2.setNumThreads(1)
    require(native.connect(),"native")
    for i in range(rig.SIZE):
        capacity()
        entry=index[i,0]
        rows.append(dict(input=entry["eyes"],**extract(pixels(folder,i,0,entry),rig.CAM)))
    require(proof==version(folder),"changed files")
    file=RESULTS/("regions_"+stamp()+".json")
    sig=store(file,dict(version=proof,synthetic=True,rows=rows))
    print(file.name,sig,flush=True)
    return file,sig


def score(folder,path,sig):
    require(re.fullmatch(r"regions_\d{8}_\d{6}_\d{6}\.json",path.name) and
            path.parent==RESULTS and path.resolve()==path and sha(path)==sig,"seal")
    data=get(path)
    require(data["synthetic"] and data["version"]==version(folder),"version mismatch")
    inputs=table(folder)
    entries=[]
    for i in range(rig.SIZE):
        row=data["rows"][i]
        require(row["input"]==inputs[i,0]["eyes"],"inputs")
        truth=rig.world(i)
        if "reason" in row or not truth["positive"]:
            entries.append(dict(visible="regions" in row,mode=truth["mode"]))
            continue
        c=field_corner.Chart((row["normal"],row["floor"]),rig.CAM)
        vertices=truth["position"]+lines.COEFFICIENTS@truth["axes"]
        uv=panels.project(vertices,rig.CAM)
        x,y,d=c.chart(uv,c.F*c.B/vertices[:,2])
        floor_y=y[::2]
        middle=np.argmax(floor_y)
        l,m,r=x.min(),x[2*middle],x.max()
        z=row["regions"][0]
        box=np.r_[z["columns"][0]-l,z["columns"][-1]-r,z["rows"][0]-y.min(),
                  z["rows"][-1]-y.max()]
        angle=float(np.rad2deg(np.arccos(np.clip(c.n@truth["up"],-1.,1.))))
        entries.append(dict(visible=True,mode=truth["mode"],deviation=box.tolist(),
            span=[l,m,r],size=[r-l,np.ptp(y)],angular=angle,footprint=y.max(),front=d[2*middle],
            depth_error=z["depth"][2]-d[2*middle],floor_error=row["floor"]-truth["high"]))
    positives=entries[:rig.N]
    for b in range(4):
        a=positives[b::4]
        obs=[x for x in a if x["visible"]]
        err=np.array([r["deviation"] for r in obs])
        print(b,len(obs),"q50",np.round(np.median(err,axis=0),2),"max",np.round(np.max(abs(err),axis=0),2),
              "normal_deg",round(np.median([r["angular"] for r in obs]),3))
    file=RESULTS/(path.stem+"_diagnostics.json")
    print(file.name,store(file,dict(prediction=sig,items=entries)))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("build")
    p.add_argument("trial")
    v=p.parse_args()
    folder=resolve(trial_path(v.build),v.trial)
    score(folder,*predict(folder))
