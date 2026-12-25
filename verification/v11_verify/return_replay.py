"""Audit routing on the same frozen development estimates used in support_replay.

This test replays the actual precomputed hypotheses. Measure speed on live
packets separately. Stored timings describe the source runs plus gate time.
"""
from support_replay import (Path,argparse,sha,store,get,wall,require,pins,artifact,inspect_vote,
                           restore,acquire,m,SIZE,time,cv2)
from geometry_v11 import return_gate as rg


def digest():
    return dict(sources=pins(),gate={k.name:sha(k) for k in (Path(__file__),Path(rg.__file__))})


def target(root,label):
    require(label.isalnum(),"use a unique tag")
    return root/("return_"+label+".json")


def cases(series,tag,direct):
    root,proof,seal,data=wall.gather(series,direct,"C")
    src=artifact(root,tag)
    tested=get(src)
    require(tested["development"] and not tested["physical"] and tested["compared"]==seal and
            tested["code"]==pins(),"changed dependencies")
    paired=[]
    for (g,i,expected,old,ref),r in zip(data,tested["rows"],strict=True):
        require((g,i,expected)==(r["group"],r["index"],r["frame"]),"wrong frame")
        paired.append((g,i,expected,old,r["results"],ref))
    return root,proof,sha(src),paired


def predict(series,label,input_tag,direct):
    cv2.setNumThreads(1)
    root,_,before,jobs=cases(series,input_tag,direct)
    _,geom,_=acquire(series)
    frozen=digest()
    path=target(root,label)
    require(not path.exists(),"choose a new label")
    out=[]
    for g,i,key,old,votes,ref in jobs:
        a=old["joint"]
        b=votes["both" if a["reason"]=="too_little_table" else "precise"]
        wall.verify(a)
        inspect_vote(b)
        data=None
        if b.get("box") or a.get("box"):
            f=restore(root/("group_%02d"%g),ref,geom)
            geom.identity(f)
            require(m.identity(f)==key,"different exposure")
            data=rg.carton_now.decoded(f["raw"])
        start=time.perf_counter()
        v=rg.decide(a,b,data,m.camera(geom))
        overhead=(time.perf_counter()-start)*1.e3
        if v.get("box"):
            require(rg.direct_record(v) or rg.return_record(v),"invalid measurement")
        ms=a["ms"]+overhead
        if not a.get("box") and a["reason"] not in ("occluded_carton","locator_fault","dim"):ms+=b["ms"]
        out.append(dict(group=g,index=i,frame=key,outcome=dict(v,ms=ms)))
    require(frozen==digest(),"changed inputs")
    print("SEALED",series,store(path,dict(code=frozen,inputs=before,rows=out,physical=False,
                                         development=True),True),flush=True)


def score(series,label,input_tag,direct):
    root,proof,seal,jobs=cases(series,input_tag,direct)
    path=target(root,label)
    records=get(path)
    require(records["code"]==digest() and records["development"] and not records["physical"] and
         seal==records["inputs"],"unsealed run")
    from parcel_score import projected_target,inspect,check_id,table
    rows=[]
    for (g,i,key,old,_,ref),r in zip(jobs,records["rows"],strict=True):
        check_id(key,ref)
        require((g,i,key)==(r["group"],r["index"],r["frame"]),"crossed comparison")
        v=r["outcome"]
        if v.get("box"):require(rg.direct_record(v) or rg.return_record(v),"bad record")
        truth=projected_target(series,g,i,proof["camera"])
        item=dict(group=g,index=i,z=truth[1] if truth else 0,positive=bool(truth))
        for name,obs in (("prior",old["prior"]),("direct",old["joint"]),("route",v)):
            a=inspect(obs,*truth) if truth else dict(returned=bool(obs.get("box")),reason=obs["reason"],ms=obs["ms"])
            item[name]=dict(a,source=obs.get("proposal"))
        rows.append(item)
    report=table(rows,series)
    print("SCORED",store(root/("return_score_"+label+".json"),dict(rows=rows,report=report,
        inputs=sha(path),code=sha(Path(__file__)),development=True,physical=False),True),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("action",choices=("predict","score"))
    p.add_argument("series",choices=(*SIZE,"all"))
    p.add_argument("label")
    p.add_argument("--input-tag",default="E2")
    p.add_argument("--direct",default="R1")
    a=p.parse_args()
    for g in (SIZE if a.series=="all" else (a.series,)):
        (predict if a.action=="predict" else score)(g,a.label,a.input_tag,a.direct)
