"""One-way location refinement. Cannot create a detection or authorize dimensions."""
from silhouette_seed_v10 import np,box_iou,need,FAIL
from stereo_location_v10 import distributed
from shape_policy_v10 import decide,supports,estimate,position_solve,prior_response
from position_fit_v10 import leaves_window

METHOD="stereo_resample_10.4"

def justify(old,new,source,kind,s,row):
    proof=row.get("proof",{})
    need(proof.get("distributed") and distributed(proof),"weak_support")
    p=proof["position"]
    d=proof["depth"]
    need(p==new and min(d["positive"],d["coverage"])>=.40 and d["raw"]>0.,"weak_foreground")
    need(s["desk"]["reserve_support"]>=.7 and new["high"]>=16,"weak_contrast")
    overlap=box_iou(old["box"],new["box"])
    need(overlap>=.5,"changed_boundary")
    if leaves_window(old["box"],new["box"]):
        need(overlap>=.75 and kind in ("border","tiles","joint","profile"),"boundary_growth")
    need(.90<new["xyz_mm"][2]/old["xyz_mm"][2]<1.1,"changed_range")
    if "mass" in old:
        # A small amount of extra clipping can improve edge purity, but a
        # lost strip of projected area must not dominate a visible centroid.
        need(new["mass"]>=old["mass"]-.10,"sparser")
        need(abs(new["delta"])<=max(2./64.,abs(old["delta"])+1./64.),"raw_disagreement")
    if kind in ("tiles","profile"):
        need(row["stats"]["converged"] and min(row["stats"]["gains"])>0.,"weak_optical_fit")
    need(kind!="entry","no_refinement")

def update(prior,rec,shape,bank):
    if not prior["found"] or "candidate" not in shape:return prior,rec
    cand=shape["candidate"]
    source,kind=cand["source"],cand["model"]
    if cand["basis"]=="native":return prior,rec
    h=bank[source]
    row=h["result"][kind]
    s=h["seed"]
    pos=row.get("proof",{}).get("position")
    try:justify(prior["position"],pos,source,kind,s,row)
    except FAIL as exc:return dict(prior,refit=dict(method=METHOD,accepted=False,reason=str(exc))),rec
    name={"surface":"observed","edges":"outline"}[source]
    evidence=dict(method=METHOD,accepted=True,source=source,model=kind,
                  previous=prior["position"],route=prior["route"])
    new=dict(prior,position=pos,refit=evidence,selected=kind,source=name)
    opts=dict(rec["options"])
    opts[name]=dict(seed=s,poses={kind:row["q"]},proof=row["proof"])
    return new,dict(rec,options=opts)

def review(left,right,q,c,cam):
    prior,rec=position_solve(left,right,q,c,cam)
    images=(left,right)
    station=prior_response(images,q,c,cam,rec["current"])
    bank={}
    if prior["found"] and "dimensions_mm" not in station:
        seeds=supports(images,q,c,cam,rec)
        bank={k:dict(seed=s,result=estimate(images,q,c,s)) for k,s in seeds.items()}
    shape=decide(prior,station,cam,q.shape,bank)
    pos,ref=update(prior,rec,shape,bank)
    return pos,shape,ref
