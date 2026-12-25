"""Apply the same stereo veto to sealed development scenes and synthetic RTL."""
import argparse
from collections import Counter
from pathlib import Path
from dev_pixels import cv2,np,stamp,store,sha,require,RESULTS
from geometry_v11 import measure
from geometry_v11.optics import native,evidence
from geometry_v11.quality import occlusion,visibility
from geometry_v11.studio import automatic
import room_verify
import metric_score
import metric_trial
import development_bench as dev

METHODS=("original","guard")
TITLE="stereo_guard"
def inputs():
    return [Path(__file__),Path(occlusion.__file__),Path(visibility.__file__),Path(automatic.__file__),*sorted(
        Path(native.__file__).parent.glob("*.py")),native.SO,native.SOURCE]


def apply(frames,cam,model):
    if "dims" not in model:return model
    try:
        proof=visibility.check(frames,cam,model)
    except measure.NUMERIC as exc:
        return dict(reason=str(exc)[:99])
    return dict(model,visibility=proof)


def measured(frames,cam,prior):
    orig=prior["unassisted"]
    return dict(original=orig,guard=apply(frames,cam,orig))


def combined(frames,cam,prior):
    orig=prior["combined"]
    return dict(original=orig,guard=apply(frames,cam,orig))


def prime(raw,cam):
    engine,row=automatic.prime(raw,cam,accelerated=True)
    item=apply(raw,cam,row["unassisted"])
    return (engine if "dims" in item else None),dict(row,unassisted=item)


def rig(build,trial):
    return room_verify.run(build,trial,prime,inputs(),TITLE)


def independent(build,trial):
    cv2.setNumThreads(1)
    require(native.connect(),"native")
    cache,table,stamp0=metric_score.select(build,trial)
    def versions():
        return {p.name:sha(p) for p in inputs()+[Path(metric_score.__file__)]}
    before=versions()
    rows=[]
    for e in table["rows"]:
        meta,raw,cam,_,_=metric_score.replay(cache,e)
        try:orig=evidence.inspect(raw,cam).model
        except measure.NUMERIC as exc:orig=dict(reason=str(exc)[:99])
        row=measured(raw,cam,dict(unassisted=orig))
        rows.append({k:room_verify.brief(v) for k,v in row.items()})
        if len(rows)%8==0:print("checked",len(rows),flush=True)
    require(versions()==before and stamp0==metric_score.select(build,trial)[2],"source changed")
    d=RESULTS/("visibility_"+stamp()+".json")
    print(d.name,store(d,dict(rows=rows,source=stamp0,files=before,synthetic=True,camera=False,rtl=True)))
    for name in METHODS:
        passed=Counter(t["kind"] for r,t in zip(rows,table["rows"],strict=True) if "dims" in r[name])
        print(name,passed)
    print("filtered",Counter(r["guard"]["reason"] for r in rows if "dims" in r["original"] and "dims" not in r["guard"]))
    require(not any(n for k,n in passed.items() if k!="independent"),"false acceptance")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("kind",choices=["measured","combined","rig","independent"])
    p.add_argument("--build")
    p.add_argument("--series")
    args=p.parse_args()
    if args.kind=="measured":
        f=dev.predict(TITLE,METHODS,measured,inputs())
        dev.score(TITLE,METHODS,f,inputs())
    elif args.kind=="combined":
        f=dev.predict("combined_visibility",METHODS,combined,inputs())
        dev.score("combined_visibility",METHODS,f,inputs())
    elif args.kind=="independent":
        independent(metric_trial.trial_path(args.build),args.series)
    else:
        rig(metric_trial.trial_path(args.build),args.series)
