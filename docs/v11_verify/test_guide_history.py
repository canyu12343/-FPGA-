"""Check guided picks on development images. Never access the blind split.

The operator is emulated with suggestions from the unassisted algorithm,
without correcting those suggestions using labels or human knowledge.
No picture is returned to the test log or stored on disk.
"""
from pathlib import Path
from collections import Counter
import zlib
from dev_pixels import cv2,np,sha,require,store,RESULTS,stamp,get
from geometry_v11 import measure
from geometry_v11.studio import guide_session as api
from geometry_v11.studio import chart_contact,chart_search
import guide_history


def versions():
    files=[Path(__file__),*(Path(m.__file__) for m in (api,api.guide_face,api.guide_corner,
       api.guide_rays,api.guide_face.guide_outline,chart_contact,chart_search,api.inspection,guide_history))]
    return {p.name:sha(p) for p in files}


def entry(service,i,ledger):
    snap,payload=service.dispatch("open",str(i))
    token=snap["token"]
    meta,raw=ledger.entry(i)
    require(meta["origin"]==snap["origin"]=="development" and snap["index"]==i and
          not snap["live"] and payload==raw and zlib.crc32(payload)==snap["sensor_crc"] and
          snap["frames"]==8 and not snap["accuracy_verified"],"wrong sample")
    record=dict(index=i,endpoint_crc=snap["sensor_crc"])
    for task in ("face","corner"):
        reason=""
        try:
            hint,_=service.dispatch("hint-"+task,token)
            require(hint["phase"]=="suggested" and "result" not in hint and not hint["automatic"],
                 "unexpected premeasurement")
            marks=hint["marks"]
            points=",".join(str(v) for pair in marks for v in pair)
            reply,_=service.dispatch(task,token,points)
            out=reply["result"]
            require(reply["origin"]=="development" and reply["phase"]=="measured" and
                reply["marks"]==marks and out["guided"] and not out["automatic"] and
                reply["sensor_crc"]==snap["sensor_crc"] and not out["accuracy_verified"],"binding")
            if task=="face":
                require("dims" not in out and not out["thickness_observed"] and
                         out["verified_frames"]>=6,"thickness inferred")
                row={"observed":out["observed"],"views":out["verified_frames"]}
            else:
                shape=measure.geometry(out["dims"],out["corners"],snap["cam"],out["xyz"])
                require(len(out["visible"])>=7 and np.allclose(shape["right"],out["right"]) and
                       np.allclose(shape["left"],out["left"]),"wrong projection")
                row=dict(dims=out["dims"],tiles=out["proof"]["tiles"])
            row["ms"]=reply["elapsed_ms"]
        except measure.NUMERIC as exc:
            reason=str(exc)[:64]
            row=dict(reason=reason)
        record[task]=row
    require(service.dispatch("release",token)[0]["phase"]=="released" and
            service.active is None,"memory retained")
    try:service.dispatch("hint-corner",token)
    except ValueError as exc:require(str(exc)=="guide_expired","revocation")
    else:raise AssertionError("released marks")
    return record


def run():
    cv2.setNumThreads(1)
    init=versions()
    ledger=guide_history.Catalog()
    ledger.index()
    ledger.worker.join(300.)
    require(ledger.index()["phase"]=="ready" and len(ledger.payload)==27,"approved inputs")
    session=api.Session(None,ledger)
    records=[]
    total=Counter()
    from handling_trial import capacity
    for i in range(27):
        capacity()
        record=entry(session,i,ledger)
        records.append(record)
        for mode in ("face","corner"):
            if "reason" not in record[mode]:total[mode]+=1
        if i%3==2:print("acquired",i+1,dict(total))
    require(versions()==init and len({e["endpoint_crc"] for e in records})==27,"drift")
    dst=RESULTS/("suggested_review_"+stamp()+".json")
    sig=store(dst,dict(history=True,suggestions=True,automatic=False,development=True,
                        images_saved=False,records=records,versions=init))
    print(dst.name,sig)
    require(sha(dst)==sig,"changed")
    ids=get(dst)["records"]
    for mode in ("face","corner"):
        success=[e["index"] for e in ids if "reason" not in e[mode]]
        errors=Counter(e[mode]["reason"] for e in ids if "reason" in e[mode])
        print(mode,len(success),success,errors)
        require(success and all(ledger.entry(i)[0]["sample"]["partition"]!="empty" for i in success),
                "empty view or no solution")
    print("PASS operator tool",len(ids),"released")


if __name__=="__main__":
    run()
