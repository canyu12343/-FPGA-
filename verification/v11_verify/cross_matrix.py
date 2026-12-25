"""Rotated engineering prisms. No access to camera observations or labelled parcels.

The same 40 synthetic objects are presented in three independently illuminated
poses. Cases without a model stay in the denominator. The association numbers
supply only grouping, not angle, dimensions, material or range, to the fit.
All three-view alternatives are sealed before comparing to the renderer.
"""
from collections import Counter
from pathlib import Path
from itertools import permutations
import argparse
import re
from dev_pixels import ROOT,RESULTS,np,cv2,sha,get,store,stamp,require
from geometry_v11 import measure,burst
from geometry_v11.quality import replicate
from geometry_v11.studio import inspection
from geometry_v11.optics import native,support
import handling_rig_score as single
from handling_trial import trial_path,resolve,capacity,rig
from room_verify import pixels
import cross_rig as turns
import cross_score as combine
import shape_profile as shared

POSES=("first","second","third")
OPTICAL=shared.MODES[2:]
METHODS=POSES+combine.ALL+OPTICAL
LIMITS=np.array([1.,1.5,2.,3.])


def versions(a,b):
    files=[Path(__file__),Path(combine.__file__),Path(single.__file__),
           Path(inspection.__file__),Path(turns.__file__),Path(shared.__file__)]
    package=ROOT/"software/host_pc/geometry_v11"
    files.extend((package/"quality").glob("*.py"))
    return dict(old=single.versions(a),poses=b.name,seal=sha(b/"index.json"),lock=turns.lock(a),
                files={p.relative_to(ROOT).as_posix():sha(p) for p in files})


def roster(a,b):
    data=get(b/"index.json")
    require(data["development"] and data["synthetic"] and not data["real"] and
            data["lock"]==turns.lock(a),"turn sources")
    rows=data["rows"]
    require([(e["index"],e["part"]) for e in rows]==
            [(i,p) for i in range(rig.N) for p in (1,2)],"turns missing")
    index=single.table(a)
    records={(i,0):(a,index[i,0]) for i in range(rig.SIZE)}
    seen={e["eyes"] for e in index.values()}
    for e in rows:
        key=(e["index"],e["part"])
        require(e["eyes"] not in seen and not e["bad_cycles"] and key not in records,"duplicate")
        seen.add(e["eyes"])
        records[key]=(b,e)
    return records


def solve(raw,cam):
    try:
        motion=burst.check([(r["raw_left"].copy(),r["raw_right"].copy()) for r in raw])
        if not np.isfinite(motion) or motion>1.:return None,dict(reason="motion")
        model,log=inspection.reconstruct(raw,cam)
    except measure.NUMERIC as exc:
        return None,dict(reason=str(exc)[:72])
    if not model:return None,dict(reason=log["combined"])
    _,floor=support.fit(native.Evidence(raw),cam,motion)
    packet=shared.describe(raw,cam,model,floor)
    visit,projection,note=packet
    return packet,dict(dims=list(visit.spans),facing=list(visit.facing),range_mm=visit.distance,
                       method=model["method"],adjusted=model["adjusted"],profile_status=note,
                       profile=projection.as_dict() if projection else None)


def mistaken(items):
    """Move just one of the three exposures between different test objects.
    Size compatibility is not a replacement for the operator identity check.
    """
    counts=Counter()
    examples=[]
    for i,j in permutations(range(len(items)),2):
        for slot in range(3):
            views=list(items[i])
            views[slot]=items[j][slot]
            counts["total"]+=1
            if None in views:counts["incomplete"]+=1;continue
            result=replicate.compare(views)
            if not result["ok"]:counts[result["reason"]]+=1;continue
            counts["compatible"]+=1
            examples.append([i,j,slot])
    return dict(counts=dict(counts),compatible=examples)


def predict(a,b):
    cv2.setNumThreads(1)
    require(native.connect(),"optical acceleration")
    start=versions(a,b)
    pairs=roster(a,b)
    records=[]
    usable=[]
    for i in range(rig.SIZE):
        shots=[]
        observations=[]
        for part in range(3 if i<rig.N else 1):
            capacity()
            folder,entry=pairs[i,part]
            data=pixels(folder,i,part,entry)
            item,report=solve(data,rig.CAM)
            observations.append(item)
            shots.append(report)
        r=dict(poses=shots)
        if i<rig.N:
            visits=[record[0] if record else None for record in observations]
            usable.append(visits)
            joint=(combine.variants(visits,rig.CAM) if None not in visits else dict(reason="incomplete"))
            if "predictions" in joint:
                opt=shared.variants(observations)
                require(np.allclose(opt["predictions"]["median"],joint["predictions"]["median"]) and
                        np.allclose(opt["predictions"]["mean"],joint["predictions"]["average"]),"baseline mismatch")
                for key in OPTICAL:
                    joint["predictions"][key]=(opt["predictions"][key] if key in opt["predictions"]
                                               else dict(reason=opt["unavailable"][key]))
            r["joint"]=joint
        records.append(r)
        if (i+1)%8==0:print("complete or withheld",i+1,flush=True)
    mixed=mistaken(usable)
    require(start==versions(a,b),"experiment changed")
    f=RESULTS/("turns_prediction_"+stamp()+".json")
    sig=store(f,dict(synthetic=True,real=False,development=True,versions=start,rows=records,mixed=mixed))
    store(f.with_suffix(".seal.json"),dict(sha256=sig))
    print(f.name,sig,flush=True)
    return f.name


def errors(pred,truth):
    pred=np.asarray(pred,float)
    require(pred.shape==(3,) and np.isfinite(pred).all() and np.min(pred)>0.,"invalid dimensions")
    ratios=pred/truth
    return (100.*(np.r_[ratios,ratios.prod()]-1.)).tolist()


def assess(rows,name):
    yes=[r for r in rows if name in r["error"]]
    stats=dict(count=len(rows),available=len(yes),sides=0,volume_also=0)
    if yes:
        x=np.abs([r["error"][name] for r in yes])
        targets=LIMITS[[r["band"] for r in yes]]
        stats.update(sides=int((x[:,:3].max(1)<targets).sum()),
                     volume_also=int((x.max(1)<targets).sum()),
                     median=np.median(x,axis=0).tolist(),p90=np.percentile(x,90,axis=0).tolist())
    return stats


def group(rows):
    return {name:assess(rows,name) for name in METHODS}


def score(a,b,name):
    require(re.fullmatch(r"turns_prediction_\d{8}_\d{6}_\d{6}\.json",name),"id")
    path=RESULTS/name
    digest=sha(path)
    require(path.resolve()==path and get(path.with_suffix(".seal.json"))==dict(sha256=digest),"seal")
    data=get(path)
    require(data["versions"]==versions(a,b) and data["synthetic"] and data["development"] and
            not data["real"] and len(data["rows"])==rig.SIZE,"prediction mismatch")
    rows=[]
    negatives=Counter()
    failure=Counter()
    reasons=Counter()
    for i,entry in enumerate(data["rows"]):
        truth=rig.world(i)
        if not truth["positive"]:
            require(len(entry["poses"])==1 and "joint" not in entry,"control")
            negatives["all"]+=1
            if "dims" in entry["poses"][0]:negatives[truth["mode"]]+=1
            continue
        err={}
        for slot,x in zip(POSES,entry["poses"],strict=True):
            if "dims" in x:err[slot]=errors(x["dims"],truth["dimensions"])
            else:failure[x["reason"]]+=1
        combined=entry["joint"]
        if "reason" in combined:reasons[combined["reason"]]+=1
        else:
            require(set(combined["predictions"])==set(combine.ALL+OPTICAL),"missing method")
            for method,shape in combined["predictions"].items():
                if not isinstance(shape,dict):err[method]=errors(shape,truth["dimensions"])
                else:reasons[method+"_"+shape["reason"]]+=1
        rows.append(dict(band=truth["band"],material=truth["mode"],error=err))
    require(len(rows)==rig.N,"positives")
    data=dict(input=digest,trial=name,split="synthetic engineering only",controls=dict(negatives),
              failures=dict(failure),joint_failures=dict(reasons),mixed=data["mixed"]["counts"],
              all=group(rows),common=group([r for r in rows if set(r["error"])==set(METHODS)]),
              tier=[group([r for r in rows if r["band"]==b]) for b in range(4)],rows=rows)
    dest=RESULTS/("turns_comparison_"+stamp()+".json")
    print(dest.name,store(dest,data))
    for k,r in data["all"].items():
        print(k,r["available"],r["sides"],r["volume_also"])
    print("controls",data["controls"],"joint refusals",data["joint_failures"],"mixed",data["mixed"])
    require(data["mixed"]["total"]==4680 and data["controls"]=={"all":24},"controls")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("build")
    p.add_argument("original")
    p.add_argument("turns")
    p.add_argument("--score")
    v=p.parse_args()
    first=resolve(trial_path(v.build),v.original)
    extra=turns.resolve(first,v.turns)
    score(first,extra,v.score or predict(first,extra))
