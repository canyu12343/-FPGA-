"""Operator marks at a visible rectangle in camera-free RTL fixtures.

Operator jitter is uniform +/-2 sensor pixels before rounding. A printed
rectangle on a wall is reported separately. It is not a free object, but
an observer can measure its printed extent. No output is a box.
"""
from pathlib import Path
from collections import Counter
import argparse
from dev_pixels import cv2,np,require,sha,get,store,stamp,RESULTS
from geometry_v11 import panels,measure
from geometry_v11.studio import guide_face as face
from room_verify import pixels
import contact_trial as desk
import upright_trial as card


def target(index,on_floor):
    if on_floor:
        s=desk.rig.plan(index)
        return desk.rig.project(s),s["wh"],s["mode"]
    s=card.rig.world(index)
    xyz=s["center"]+(face.SIGNS*(s["wh"]/2.))@s["axis"][:2]
    return panels.project(xyz,card.rig.CAM),s["wh"],s["mode"]


def seals():
    paths=[Path(__file__),*(Path(obj.__file__) for obj in
        [card,desk,card.rig,desk.rig,face,face.guide_outline,face.chart_contact,face.chart_search,face.panel,face.burst,face.native,panels])]
    paths.extend((face.native.SOURCE,face.native.SO,face.native.TAG))
    return {p.name:sha(p) for p in paths}


def test(build,trial,digest,on_floor):
    cv2.setNumThreads(1)
    require(face.native.connect(),"native")
    loader=desk if on_floor else card
    folder,items=loader.source(card.trial_path(build),trial,digest)
    require(len(items)==36 and desk.rig.CAM==card.rig.CAM,"roster")
    before=seals()
    rng=np.random.default_rng(822031)
    record=[]
    for index,entry in enumerate(items):
        card.capacity()
        frames=pixels(folder,index,0,entry)
        uv=target(index,on_floor)[0]
        taps=np.clip(np.rint(uv+rng.uniform(-2.,2.,uv.shape)),0.,[639.,479.]).astype(int).tolist()
        try:
            result=face.measure_face(frames,dict(card.rig.CAM),taps)
            require("dims" not in result and not result["thickness_observed"] and
                    result["guided"] and not result["automatic"],"overclaim")
        except measure.NUMERIC as exc:result=dict(reason=str(exc)[:64])
        record.append(dict(pixels=entry["eyes"],selection=taps,result=result))
        if not len(record)%9:print("operator",len(record))
    require(before==seals(),"source change")
    out=RESULTS/("metric_face_selection_"+stamp()+".json")
    sig=store(out,dict(versions=before,operator=True,synthetic=True,camera=False,
                  origin=trial,input_digest=digest,rows=record))
    print(out.name,sig)
    score(out,sig,on_floor)


def score(out,sig,on_floor):
    require(sha(out)==sig,"receipt")
    items=get(out)
    errors=[]
    failures=Counter()
    no=[]
    sheets=[]
    observed=[]
    for i,row in enumerate(items["rows"]):
        res=row["result"]
        _,dims,kind=target(i,on_floor)
        if "observed" in res:
            if i<20:
                delta=100.*(np.asarray(res["observed"])/dims-1.)
                errors.append(delta)
                observed.append(i)
            elif kind=="wall":sheets.append(i)
            else:no.append(i)
        elif i<20:failures[res["reason"]]+=1
    report=dict(positive=observed,negative=no,printed=sheets,errors=np.asarray(errors).tolist(),
          reasons=dict(failures),digest=sig)
    path=RESULTS/(out.stem+"_report.json")
    print(path.name,store(path,report))
    print("available",len(errors),"of 20","confirmed",observed,"false",no,"flat graphic",sheets)
    if errors:print("abs median/max",np.percentile(abs(np.asarray(errors)),[50,100],axis=0))
    print("causes",failures)
    require(not no and errors,"failed controls")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("build")
    parser.add_argument("run")
    parser.add_argument("digest")
    parser.add_argument("--contact",action="store_true")
    opts=parser.parse_args()
    test(opts.build,opts.run,opts.digest,opts.contact)
