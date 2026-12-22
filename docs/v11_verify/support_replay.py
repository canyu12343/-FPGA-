"""Stratified Q6 hypotheses. Generate before joining any labels."""
from wall_replay import (Path,sha,get,store,require,acquire,restore,cv2,m,time,SIZE,argparse,verify,
                         votes,visibility)
import wall_replay as wall
from geometry_v11 import support_vote as sv,surface_hint


VARIANTS={"strata":1,"patch":4,"both":5,"precise":6}


def pins():
    return dict(wall=wall.pins(),solver={p.name:sha(p) for p in
        (Path(__file__),Path(sv.__file__),Path(surface_hint.__file__),sv.MODULE,sv.SOURCES[0])})


def artifact(root,label):
    require(label.isalnum(),"invalid tag")
    return root/("support_test_"+label+".json")


def inspect_vote(v):
    verify(v)
    if v.get("guide"):
        require(surface_hint.checked(v["guide"]) and not v.get("box") and not v.get("plane"),"guide counted as measured")
    if "return_face" in v:require(sv.supported(v),"bad wall consensus")
    if v["reason"]=="occluded_carton":
        require(visibility.valid(v["visibility"]) and visibility.blocked(v["visibility"]) and
                not v.get("box"),"invalid veto")
    if v.get("box") and v.get("proposal")=="upright_votes":
        require(sv.valid(v["support_fit"]) and votes.valid(v["wall"]),"missing support proof")


def predict(series,label,input_tag):
    cv2.setNumThreads(1)
    require(sv.attach(),"build support_vote first")
    root,_,digest,data=wall.gather(series,input_tag,"C")
    _,geom,_=acquire(series)
    dest=artifact(root,label)
    require(not dest.exists(),"new run label required")
    frozen=pins()
    records=[]
    for j,(g,i,expected,_,ref) in enumerate(data):
        f=restore(root/("group_%02d"%g),ref,geom)
        geom.identity(f)
        require(m.identity(f)==expected,"wrong frame")
        info=f["certificate"]
        meta=dict(cam=m.camera(geom),dim=m.describe(f)["dim"],loc_ok=info["loc_ok"],loc_error=info["loc_error"])
        obs={}
        order=list(VARIANTS)
        a=j%len(order)
        for k in order[a:]+order[:a]:
            t=time.perf_counter()
            v=sv.camera(meta,f["raw"],VARIANTS[k])
            obs[k]=dict(v,ms=1000*(time.perf_counter()-t))
            inspect_vote(v)
        records.append(dict(group=g,index=i,frame=expected,results=obs))
    require(frozen==pins(),"inputs changed")
    print("FROZEN",series,len(records),store(dest,dict(rows=records,development=True,physical=False,
        code=frozen,compared=digest),True),flush=True)


def score(series,label,input_tag):
    root,proof,digest,data=wall.gather(series,input_tag,"C")
    path=artifact(root,label)
    frozen=get(path)
    require(frozen["development"] and not frozen["physical"] and frozen["code"]==pins()
            and digest==frozen["compared"],"stale comparison")
    from parcel_score import projected_target,inspect,check_id,table
    scored=[]
    for (g,i,expected,old,ref),row in zip(data,frozen["rows"],strict=True):
        check_id(expected,ref)
        require((g,i,expected)==(row["group"],row["index"],row["frame"]) and
                set(row["results"])==set(VARIANTS),"crossed estimates")
        gt=projected_target(series,g,i,proof["camera"])
        r=dict(group=g,index=i,z=gt[1] if gt else 0,positive=bool(gt))
        for v in row["results"].values():inspect_vote(v)
        for k,v in dict(prior=old["prior"],first=old["first"],joint=old["joint"],**row["results"]).items():
            info=inspect(v,*gt) if gt else dict(returned=bool(v.get("box")),reason=v["reason"],ms=v["ms"])
            r[k]=dict(info,source=v.get("proposal"))
        scored.append(r)
    report=table(scored,series)
    print("SCORED",store(root/("support_score_"+label+".json"),dict(rows=scored,development=True,
             physical=False,inputs=sha(path),report=report,code=sha(Path(__file__))),True))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("action",choices=("predict","score"))
    parser.add_argument("series",choices=(*SIZE,"all"))
    parser.add_argument("label")
    parser.add_argument("--input-tag",default="R1")
    a=parser.parse_args()
    for series in (SIZE if a.series=="all" else (a.series,)):
        (predict if a.action=="predict" else score)(series,a.label,a.input_tag)
