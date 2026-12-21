"""Verified visible-pixel centroids for offline OSC9 review.

The numeric estimator accepts a rectified pair, its raw Q6 raster, quality
bits and active camera parameters. The depth sample set and the envelope of
a rigid pose can be exported independently. No box size is released here.
"""
from stereo_location_v10 import (measured,first_measurement,camera_ok,need,check_planes,valid_proof,
                                candidates,choice,diagnostics,FAIL,np,box_iou,distributed)
from edge_profile_v10 import refine

METHOD="visible_samples_v10.3"

def leaves_window(old,new):
    """The radius of the matching support is five pixels on each side."""
    a=np.array(old,dtype=float)
    b=np.array(new,dtype=float)
    return bool(np.any(np.r_[a[:2]-b[:2],b[2:]-a[2:]]>5.))


def reliable_outline(diag):
    return (diag.get("tiles",0)>=5 and diag.get("shift50",np.inf)<.5 and
            diag.get("drift",np.inf)<=5. and diag.get("last",np.inf)<=.25)

def decide(loc,options,*,consensus=False):
    shortlist={}
    veto={}
    selected={}
    for name,item in options.items():
        if "start" not in item:continue
        first=item["start"]
        stage="start"
        if loc["found"] and "position" in first:
            b=first["position"]["box"]
            stable=reliable_outline(item.get("outer_fit",{}))
            alt=item.get("outer",{}).get("position")
            corroborated=stable and alt is not None and box_iou(alt["box"],b)>=.75
            if leaves_window(loc["box"],b):
                # A prior from one depth-connected component may cover the
                # top only. Both native images must confirm any expansion.
                if not corroborated:
                    veto[name]="unconfirmed_growth"
                    continue
            # The refined selection has to satisfy exactly the same depth
            # and mass tests. It cannot create a detection on its own.
            if not distributed(first) and corroborated and distributed(item["outer"]):
                first=item["outer"]
                stage="outer"
        selected[name]=stage
        shortlist[name]=(item["seed"],first)
    val=choice(loc,shortlist)
    name=val["source"]
    val.update(method=METHOD,guard=veto)
    if name not in options:return val
    rec=options[name]
    tests=[selected[name]]
    if consensus and selected[name]=="start" and val["route"]=="resampled":
        # Only a physically observed set of original codes can represent the
        # consensus. Never average independent boxes or issue a predicted Z.
        for mode in ("outer","seams"):
            d=rec.get(mode,{})
            fit=rec.get(mode+"_fit",{})
            if ("position" in d and reliable_outline(fit) and distributed(d)
                and box_iou(d["position"]["box"],val["position"]["box"])>=.75):
                tests.append(mode)
    if len(tests)>2:
        z=np.array([rec[t]["position"]["xyz_mm"] for t in tests])
        dist=np.linalg.norm(z[:,None]-z,axis=-1)
        which=tests[int(np.argmin(dist.sum(axis=1)))]
    else:which=selected[name]
    return dict(val,selected=which,position=rec[which]["position"])

def build(images,q,c,cam,loc,prior,consensus=False):
    options={}
    for name,(seed,entry) in candidates(images,q,c,cam,loc,prior):
        if "position" not in entry:continue
        info=dict(seed=seed,start=entry,poses={"start":seed["start"]})
        options[name]=info
        if loc["found"] and (not distributed(entry) or consensus or leaves_window(loc["box"],entry["position"]["box"])):
            for mode in (("outer","seams") if consensus else ("outer",)):
                try:
                    pose,fit=refine(images,seed,mode=="seams")
                    info[mode+"_fit"]=fit
                    info["poses"][mode]=pose.tolist()
                    info[mode]=diagnostics(images,q,c,seed,pose)
                except FAIL as e:info[mode]=dict(reason=str(e) or type(e).__name__)
        picked=decide(loc,options,consensus=consensus)
        if picked["source"]==name:break
    return decide(loc,options,consensus=consensus),options

def solve(left,right,q,c,cam,consensus=False):
    camera_ok(cam)
    images=(left,right)
    check_planes(images,q,c)
    loc=measured(q,c,cam,images)
    if loc["found"]:need(valid_proof(loc),"invalid_location")
    prior=first_measurement(images,q,c,cam)
    result,records=build(images,q,c,cam,loc,prior,consensus)
    return result,dict(location=loc,current=prior,options=records)
