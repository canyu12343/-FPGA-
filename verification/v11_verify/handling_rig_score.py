"""Camera-free stress test. Seal every prediction before using analytic dimensions."""
from collections import Counter
from pathlib import Path
import argparse
import re
from dev_pixels import ROOT,RESULTS,cv2,np,sha,stamp,store,get,require
from handling_trial import rig,trial_path,resolve,lock,capacity
from room_verify import pixels,brief,refit
from geometry_v11 import measure,burst
from geometry_v11.studio import automatic
from geometry_v11.quality import visibility,static_review,solid_evidence
import static_review_score
from geometry_v11.optics import native


def versions(folder):
    package=ROOT/"software/host_pc/geometry_v11"
    src=[Path(__file__),Path(__file__).with_name("room_verify.py"),
         Path(automatic.__file__),Path(visibility.__file__),native.SOURCE,native.SO,native.TAG]
    src.append(Path(solid_evidence.__file__))
    src.extend(static_review_score.files())
    for sub in ("","field_lab","joint","optics"):
        src.extend((package/sub).glob("*.py"))
    return dict(entries={p.relative_to(ROOT).as_posix():sha(p) for p in src},cache=sha(folder/"index.json"),
                lock=lock(folder.parent),trial=folder.name)


def table(folder):
    data=get(folder/"index.json")
    require(data["synthetic"] and not data["real"] and data["development"] and
            data["lock"]==lock(folder.parent),"trial type")
    items=data["rows"]
    require([(r["index"],r["part"]) for r in items]==list(rig.schedule()) and
            len({r["eyes"] for r in items})==len(items) and all(not r["bad_cycles"] for r in items),
            "missing inputs")
    return {(r["index"],r["part"]):r for r in items}


def one(raw,cam):
    try:
        motion=burst.check([(r["raw_left"].copy(),r["raw_right"].copy()) for r in raw])
        require(np.isfinite(motion),"nonfinite")
        if motion>1.:return None,{key:dict(reason="motion") for key in ("original","initial","review")}
        engine,data=automatic.prime(raw,cam,accelerated=True)
    except measure.NUMERIC as exc:
        missing=dict(reason=str(exc)[:72])
        return None,dict(original=missing,initial=missing,review=missing)
    original=data["unassisted"]
    shape=brief(original)
    if engine is None:
        require("dims" not in shape,"engine mismatch")
        return None,dict(original=shape,initial=shape,review=shape)
    try:
        automatic.confirm(raw,cam,original,engine)
    except measure.NUMERIC as exc:
        failure=dict(reason=str(exc)[:72])
        return None,dict(original=shape,initial=failure,review=failure)
    # Static re-evaluation must not replace the independent realtime engine.
    try:
        solved=static_review.solve(raw,cam,data["floor"],original)
        solid_evidence.outside(solved,cam,solid_evidence.observations(raw)[1])
        second=dict(brief(solved),applied=solved["review"]["applied"])
    except measure.NUMERIC as exc:
        second=dict(reason=str(exc)[:72])
    return engine,dict(original=shape,initial=shape,review=second)


def predict(folder):
    cv2.setNumThreads(1)
    require(native.connect(),"native")
    pre=versions(folder)
    items=table(folder)
    rows=[]
    for i in range(rig.SIZE):
        capacity()
        raw=pixels(folder,i,0,items[i,0])
        engine,record=one(raw,rig.CAM)
        if (i,1) in items:
            future=pixels(folder,i,1,items[i,1])
            record["independent"]=[refit(engine,f) for f in future]
        rows.append(record)
        if len(rows)%8==0:print("solved or withheld",len(rows),flush=True)
    require(pre==versions(folder),"changed sources")
    d=RESULTS/("handling_prediction_"+stamp()+".json")
    digest=store(d,dict(versions=pre,rows=rows,synthetic=True,camera=False))
    print(d.name,digest,flush=True)
    return d.name,digest


def score(folder,filename,digest):
    require(re.fullmatch(r"handling_prediction_\d{8}_\d{6}_\d{6}\.json",filename),"prediction ID")
    f=RESULTS/filename
    require(f.resolve()==f and sha(f)==digest,"changed predictions")
    d=get(f)
    require(d["versions"]==versions(folder) and d["synthetic"] and not d["camera"],"prediction scope")
    require(len(d["rows"])==rig.SIZE,"prediction count")
    stats=Counter()
    negative=Counter()
    errors=[]
    second=[]
    follow=[]
    detail=[]
    types={}
    limits=[1.,1.5,2.,3.]
    for i,r in enumerate(d["rows"]):
        w=rig.world(i)
        b=w["band"]
        target=rig.RANGE[b]
        kind=w["mode"]
        old="dims" in r["original"]
        pub="dims" in r["initial"]
        checked="dims" in r["review"]
        require((not pub or old) and (not checked or pub) and
                (("independent" in r)==w["positive"]),"unsupported shape")
        entry=dict(mode=kind,band=b,original=old,initial=pub,reason=r["initial"].get("reason"))
        entry.update(review=checked,applied=r["review"].get("applied"),review_reason=r["review"].get("reason"))
        detail.append(entry)
        if not w["positive"]:
            stats["controls"]+=1
            stats["original_controls"]+=int(old)
            if pub:negative[kind]+=1
            stats["static_controls"]+=int(checked)
            continue
        def error(m):
            sides=np.asarray(m["dims"])/w["dimensions"]
            return 100.*(np.r_[sides,np.prod(sides),m["rig_range_mm"]/target]-1.)
        def passes(e):
            return int(np.max(np.abs(e[:3]))<limits[b])
        stats["cases"]+=1
        stats["original"]+=int(old)
        require(len(r["independent"])==8,"future burst missing")
        stats["opportunities"]+=8
        for key in [kind,str(round(target))]:
            t=types.setdefault(key,Counter())
            t["total"]+=1
            t["models"]+=int(pub)
        if not pub:continue
        stats["initial"]+=1
        e=error(r["initial"])
        errors.append(e)
        stats["pass_initial"]+=passes(e)
        entry.update(error_pct=e.tolist())
        if checked:
            stats["review"]+=1
            stats["applied"]+=int(r["review"]["applied"])
            v=error(r["review"])
            second.append(v)
            stats["pass_review"]+=passes(v)
            stats["gained"]+=int(passes(v)>passes(e))
            stats["lost"]+=int(passes(v)<passes(e))
            entry.update(review_pct=v.tolist())
            for key in [kind,str(round(target))]:
                types[key]["review"]+=1
                types[key]["pass_review"]+=passes(v)
        a=streak=visible=0
        for s in r["independent"]:
            if "dims" not in s:
                a=0
                continue
            a+=1
            streak=max(streak,a)
            stats["updated"]+=1
            u=error(s)
            follow.append(u)
            if a>=2:
                visible+=1
                stats["two_votes"]+=1
                stats["pass_updated"]+=passes(u)
        entry.update(longest=streak,eligible=visible)
        stats["verified"]+=int(streak>=2)
        for key in [kind,str(round(target))]:
            types[key]["pass"]+=passes(e)
            types[key]["verified"]+=int(streak>=2)
    summary=dict(counts=dict(stats),false=dict(negative),strata={k:dict(a) for k,a in types.items()})
    for name,seq in [("first",errors),("review",second),("future",follow)]:
        if len(seq):summary[name]=np.percentile(np.abs(seq),[50,90],axis=0).tolist()
    out=RESULTS/("handling_score_"+stamp()+".json")
    print(out.name,store(out,dict(synthetic=True,camera=False,summary=summary,rows=detail,
                                 prediction=filename,sha=digest)))
    print(summary)
    require(stats["initial"] and stats["verified"] and not negative,"control acceptance or trivial rejection")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("build")
    p.add_argument("trial")
    p.add_argument("--score",nargs=2)
    args=p.parse_args()
    folder=resolve(trial_path(args.build),args.trial)
    score(folder,*(args.score or predict(folder)))
