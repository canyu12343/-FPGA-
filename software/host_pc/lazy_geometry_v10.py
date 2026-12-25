"""Demand-driven offline geometry, with the same decisions as exhaustive review.

Keep position independent of dimensions. The shapes follow the same ordered
rules as shape_policy_v10. Only the selected pose needs full Q6 evidence for
the final uncertainty and position guards.
"""
from face_bundle_v10 import (np,unpack,FAIL,align,trial,patch_fit,local_fit,
                             observations,joint,optimize,evidence)
from pose_start_v10 import begin
from position_refit_v10 import position_solve,prior_response,decide,update

def seed_for(name,images,q,c,cam,rec):
    if name=="edges":return trial(images,q,c,cam,rec["location"])
    if name!="surface":raise KeyError(name)
    if not rec["current"].get("valid"):return None
    s=rec["options"].get("observed",{}).get("seed")
    if not s:s=begin(images,q,c,cam,rec["current"])
    return align(images,q,c,s)

def prepare(name,images,q,c,cam,rec):
    try:s=seed_for(name,images,q,c,cam,rec)
    except FAIL:return None
    if s is None:return None
    t=dict(entry=dict(q=s["start"],stats={}))
    for key,fn in (("tiles",patch_fit),("profile",local_fit)):
        try:
            p,info=fn(images,s)
            t[key]=dict(q=p.tolist(),stats=info)
        except FAIL as exc:t[key]=dict(reason=str(exc) or type(exc).__name__)
    return dict(seed=s,result=t)

def register(images,q,c,record):
    s,t=record["seed"],record["result"]
    sc=unpack(s["table"])
    src=t["tiles"] if "q" in t["tiles"] else t["profile"]
    q0=np.array(src.get("q",s["start"]))
    blur=src.get("stats",{}).get("blur",1.)
    try:
        obs,bad=observations(images,q,c,sc,q0,s["sigma"],s["desk"])
        t.update(observations=obs,unsupported=bad)
    except FAIL as exc:
        t["reason"]=str(exc) or type(exc).__name__
        return
    if not obs:return
    for key in ("joint","border"):
        try:
            if key=="joint":p,info=joint(images,s,obs,q0,blur)
            else:p,info=optimize(images,q0,sc,s["desk"],obs,mode="consensus")
            t[key]=dict(q=p.tolist(),stats=info)
        except FAIL as exc:t[key]=dict(reason=str(exc) or type(exc).__name__)

def select(prior,station,cam,images,q,c,rec):
    bank={}
    def inspect():
        return decide(prior,station,cam,q.shape,bank)
    def found(shape,phase):
        return shape.get("candidate",{}).get("basis")==phase
    if not prior["found"] or "dimensions_mm" in station:return inspect(),bank
    # Evaluate candidates in order. A seed alone is never a reason to stop.
    selected=None
    for key in ("edges","surface"):
        a=prepare(key,images,q,c,cam,rec)
        if not a:continue
        bank[key]=a
        h=inspect()
        if found(h,"panels"):
            selected=h
            break
    if selected is None:
        for key in ("surface","edges"):
            if key not in bank:continue
            register(images,q,c,bank[key])
            h=inspect()
            if found(h,"registered"):
                selected=h
                break
    if selected is not None:
        item=selected["candidate"]
        r=bank[item["source"]]
        row=r["result"][item["model"]]
        try:row["proof"]=evidence(images,q,c,r["seed"],np.array(row["q"]))
        except FAIL as exc:row["rejection"]=str(exc) or type(exc).__name__
    return inspect(),bank

def infer(left,right,q,c,cam):
    images=(left,right)
    prior,rec=position_solve(left,right,q,c,cam)
    station=prior_response(images,q,c,cam,rec["current"])
    shape,bank=select(prior,station,cam,images,q,c,rec)
    pos,ref=update(prior,rec,shape,bank)
    return pos,shape,ref,bank

def review(left,right,q,c,cam):
    return infer(left,right,q,c,cam)[:3]

