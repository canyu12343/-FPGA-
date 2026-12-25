"""Development exposures only. Project E97 Q6 into the XYZ8 numerical format.

No chart or size labels enter the spatial grouping. This is a consistency
check against existing geometric models, not independent XYZ ground truth.
"""
from collections import Counter
from pathlib import Path
import argparse
import re
from dev_pixels import cv2,np,require,stamp,sha,get,store
import development_bench as db
import floor_probe as registry
import mark_bench
import ground_history
from geometry_v11 import support_profile as axes
from geometry_v11.quality import cloud_profile as cloud
import cargo_cases as trial


def software():
    return db.versions([Path(__file__),Path(axes.__file__),Path(registry.__file__),
                        Path(mark_bench.__file__),*trial.files()])


def observe(f,cam):
    q,c=f["disp_q"],f["conf"]
    mask=axes.reference(q,c)
    code=(c&254)|mask.astype(np.uint8)
    payload=cloud.reference(q,code,cloud.coefficients(cam)).tobytes()
    return trial.one(q,code,payload,cam)


def run():
    before=software()
    rows={}
    for key,frames,cam,bank,prior in registry.inputs():
        require(key not in rows and len(frames)==8,"burst order")
        rows[key]=dict(samples=[observe(f,cam) for f in frames],
                       sensor_sha256=prior["sensor_sha256"])
        if len(rows)%5==0:print(len(rows),flush=True)
    require(len(rows)==27 and software()==before,"roster or software changed")
    out=db.path("cargo_points_"+stamp()+".json")
    value=store(out,dict(source=before,development_only=True,blind_opened=False,rows=rows,
                   simulated_packing=True,camera_images_saved=False))
    store(db.path(out.stem+".seal.json"),dict(sha256=value))
    print(out.name,value,flush=True)
    return out.name


def assess(name):
    from joint_score import sealed
    require(re.fullmatch(r"cargo_points_\d{8}_\d{6}_\d{6}\.json",name),"name")
    link=db.path(name)
    check=sha(link)
    require(check==get(db.path(link.stem+".seal.json"))["sha256"],"changed record")
    pack=get(link)
    require(pack["development_only"] and not pack["blind_opened"] and pack["simulated_packing"]
            and pack["source"]==software(),"wrong packet namespace")
    a,b,groups,_,empty,_=sealed(db.JOINT_PRED)
    ref=db.path(ground_history.FIT)
    require(sha(ref)==ground_history.DIGEST,"wrong model bank")
    models=get(ref)["rows"]
    require(set(models)==set(pack["rows"])==set(a),"coverage")
    stats={}
    counts=Counter()
    for key,item in pack["rows"].items():
        box=models[key]["review"]
        require(item["sensor_sha256"]==models[key]["sensor_sha256"]==a[key]["sensor_sha256"]
                and len(item["samples"])==8,"wrong pixels")
        role="blank" if key in empty else "early" if key in b else "measured"
        tier=0 if key in empty else int(b[key]["key"][0] if key in b else groups[key]["dist_tier_mm"])
        seen=Counter()
        dif=[]
        for r in item["samples"]:
            seen[r["cause"]]+=1
            seen["floor"]+=int("floor" in r)
            if r["available"]:
                obs=mark_bench.compare(r["record"],box)
                if obs["available"]:
                    seen["common"]+=1
                    seen["inside"]+=int(obs["inside"])
                    dif.append(obs["nearest_boundary_mm"])
        counts.update({role+"_"+k:v for k,v in seen.items()})
        if seen["ok"]>=6:counts[role+"_six"]+=1
        stats[key]=dict(role=role,band=tier,model="dims" in box,counts=dict(seen),gap=dif)
    print(dict(counts))
    for role in ["blank","early","measured"]:
        for k,e in stats.items():
            if e["role"]==role:
                print(role,e["band"],e["model"],e["counts"].get("ok",0),
                        e["counts"].get("inside",0),np.round(np.median(e["gap"]),1) if e["gap"] else None)
    dest=db.path("cargo_consistency_"+stamp()+".json")
    print(dest.name,store(dest,dict(reference=ground_history.DIGEST,sealed=check,
        prediction=name,counts=dict(counts),by_id=stats,accuracy_verified=False)),flush=True)


if __name__=="__main__":
    q=argparse.ArgumentParser()
    q.add_argument("--score")
    p=q.parse_args()
    cv2.setNumThreads(1)
    assess(p.score or run())
