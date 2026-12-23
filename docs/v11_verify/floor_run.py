"""Check camera displacement plus measured-floor illumination on approved inputs."""
from pathlib import Path
from collections import Counter
import time
from dev_pixels import get,sha,stamp,store,require
import development_bench as db
from geometry_v11 import measure
from geometry_v11.optics import native
import floor_probe as fp
import floor_contours as fc
import warp_trial as core

METHODS=("review","wall","strips")
TITLE="registered"


def files():
    return [Path(__file__),Path(fc.__file__),*core.files(),*fp.sources()]


def solve(frames,cam,bank,prior):
    try:
        _,ref,ev,_=core.initialize(frames,cam,prior)
    except measure.NUMERIC as e:
        ref=dict(reason=str(e)[:80])
        ev=native.Evidence(frames)
    output=dict(review=ref)
    blank,description=fp.observation(frames,cam,bank,prior["floor"]) if "normal" in prior["floor"] else (
        None,dict(reason="no_floor"))
    output["alignment"]=description
    if blank is None:
        output["wall"]=dict(reason=description["reason"])
        output["strips"]=dict(ref,applied=False,cause=description["reason"])
        return output
    try:
        output["wall"]=fc.solve(frames,ev,blank)
    except measure.NUMERIC as e:output["wall"]=dict(reason=str(e)[:78])
    if "dims" not in ref:
        output["strips"]=dict(ref,applied=False,cause="missing_model")
        return output
    try:
        added,proof=fc.refine(ev.eyes,ev.observed,blank,ref)
        fc.solid_evidence.check(added,cam,ev.eyes,ev.observed)
        fc.visibility.check(frames,cam,added)
        output["strips"]=dict(added,applied=True,evidence=proof)
    except measure.NUMERIC as e:output["strips"]=dict(ref,applied=False,cause=str(e)[:70])
    return output


def predict():
    require(native.connect(),"native")
    source=db.versions(files())
    data={}
    counts=Counter()
    start=time.monotonic()
    for key,raw,camera,bank,prior in fp.inputs():
        now=time.monotonic()
        result=solve(raw,camera,bank,prior)
        for name in METHODS:
            db.check(result[name],camera)
            counts[name]+=int("dims" in result[name])
        counts["alignment"]+=int("accepted" in result["alignment"])
        counts["strips_changed"]+=int(result["strips"]["applied"])
        data[key]=dict(result,sensor_sha256=prior["sensor_sha256"],ms=(time.monotonic()-now)*1000.)
        if len(data)%5==0:print(len(data),round(time.monotonic()-start,1),dict(counts),flush=True)
    require(len(data)==27 and source==db.versions(files()),"input or version drift")
    f=db.path(TITLE+"_fit_"+stamp()+".json")
    digest=store(f,dict(rows=data,methods=METHODS,source=source,development_only=True,
                        blind_opened=False,accuracy_verified=False))
    store(db.path(f.stem+".seal.json"),dict(sha256=digest,methods=METHODS))
    print(f.name,digest,dict(counts),flush=True)
    return f.name


if __name__=="__main__":
    db.score(TITLE,METHODS,predict(),files())
