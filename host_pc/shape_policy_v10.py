"""Offline geometry selection based on measured optical evidence only.

The locked station decision is returned unchanged. Additional shape fits are
inspection products, always marked diagnostic, including well-conditioned fits.
Independent native Q6 support governs location and the set of mesh vertices.
"""
from cuboid_review_v10 import (np,need,FAIL,spans,posed,bounds,box_iou,diffuse,budget,
                              FACTOR,sensitivity,position_solve,prior_response)
from face_bundle_v10 import supports,estimate
from rigid_kernels_v9 import project_jacobian
from silhouette_seed_v10 import unpack

METHOD="calibrated_faces_10.2"

def uniform(result):
    return any("stats" in result.get(k,{}) and diffuse(result[k]["stats"]) for k in ("tiles","profile"))

def order(bank):
    # Uniform visible panels carry strong creases but little texture.
    # A texture on a face requires an observation in both eyes and raw Q6.
    for source in ("edges","surface"):
        t=bank.get(source,{}).get("result",{})
        if uniform(t):
            for kind in ("tiles","profile"):
                h=t.get(kind,{})
                if "q" in h and h["stats"]["converged"]:yield source,kind,"panels"
    for source in ("surface","edges"):
        t=bank.get(source,{}).get("result",{})
        if not t.get("observations"):continue
        for kind in ("border","joint"):
            h=t.get(kind,{})
            if "q" not in h or not h["stats"].get("converged",True):continue
            yield source,kind,"registered"
    if "surface" in bank:yield "surface","entry","native"

def signature(p):
    a=spans(p)
    return np.r_[a,np.prod(a)]

def inspect_uncertainty(s,t,kind,model,cam):
    alt={"border":"joint","joint":"border","tiles":"profile","profile":"tiles"}.get(kind)
    need(alt and "q" in t.get(alt,{}),"no_comparison")
    diag=t[kind]["stats"]
    control=t[alt]["stats"]
    need(control.get("converged",True),"unstable_control")
    sig=lambda p:p["sensitivity"] if "sensitivity" in p else p["sigma_pct"]
    sigma=np.maximum(sig(diag),sig(control))
    a,b=signature(t[kind]["q"]),signature(t[alt]["q"])
    change=100.*abs(np.log(a/b))
    z=model["xyz_mm"][2]
    limit=budget(z)
    table=s["desk"]["sigma_px"]*100.*z/(cam["fx"]*cam["baseline_mm"])
    random=FACTOR*np.hypot(sigma,table*np.array([1.,1.,1.,3.]))
    total=change+random
    need(np.isfinite(total).all() and min(total)>0.,"bad_stress")
    optics=sensitivity(model,cam)
    thresholds=dict(control=alt,limit_pct=limit,change_pct=change.tolist(),
                    random_pct=random.tolist(),stress_pct=total.tolist(),calibration=optics)
    decision=[]
    h=t[kind].get("proof",{})
    if not h.get("distributed") or h["depth"]["coverage"]<.50 or h["depth"]["positive"]<.60:
        decision.append("sparse_raw")
    if min(a[:3])*cam["fx"]/z<5.:decision.append("subsupport")
    if not .46<diag["blur"]<1.65 or min(diag["gains"])<=0.:decision.append("unstable_optics")
    if kind in ("tiles","profile"):
        if not all(v["seam"] and min(v["seam"])>=3. for v in diag["eyes"]):decision.append("weak_seam")
    else:
        residuals=diag.get("residuals",diag.get("face_residuals",[]))
        if len(residuals)<2 or max(map(abs,residuals))>3.:decision.append("weak_faces")
    return dict(thresholds,questions=decision,conditional=bool(not decision and max(total)<limit),
                stable_under_camera_excursions=bool(not decision and max(total+optics["worst_pct"])<limit))

def assess(position,cam,shape,s,entry):
    desk=s["desk"]
    need(desk["support"]>=.7 and desk["reserve_support"]>=.7 and desk["correlation"]>=.8
         and abs(desk["shift_y_px"])<.5,"desk_unconfirmed")
    p=np.asarray(entry["q"])
    sc=unpack(s["table"])
    d=spans(p)
    need(sc[1]>d[2]+3.,"invalid_height")
    model=posed(p,s,cam)
    need(135.<model["xyz_mm"][2]<4500.,"unsupported_scale")
    for e in (0,1):
        uv=project_jacobian(p,*sc,e)[0]+[0.,e*desk["shift_y_px"]]
        need(np.all(uv>=2.) and np.all(uv<=np.asarray(shape[::-1])-3.),"clipped")
    loc=position["position"]
    overlap=box_iou(bounds(np.asarray(model["corners_px"])),loc["box"])
    need(overlap>=.5,"different_projection")
    # The visible-surface centroid should be in the range of the model,
    # allowing for a quarter pixel of registered Q6 disparity uncertainty.
    z=np.array(model["corners_xyz_mm"])[:,2]
    fb=cam["fx"]*cam["baseline_mm"]
    d0=fb/loc["xyz_mm"][2]
    need(fb/z.max()-.25<=d0<=fb/z.min()+.25,"different_depth")
    return dict(model,overlap=overlap,spans_mm=d.tolist(),volume_cm3=float(np.prod(d)*.001))

def decide(position,prior,cam,shape,bank):
    keep=dict(method=METHOD,field_verified=False)
    if "dimensions_mm" in prior:return dict(keep,state="v9_retained",station=prior)
    if not position["found"]:return dict(keep,state="unresolved",reason="no_position")
    skipped={}
    for source,kind,basis in order(bank):
        s,t=bank[source]["seed"],bank[source]["result"]
        try:model=assess(position,cam,shape,s,t[kind])
        except FAIL as exc:
            skipped[source+"_"+kind]=str(exc)
            continue
        candidate=dict(model,model=kind,source=source,basis=basis)
        result=dict(keep,state="diagnostic",candidate=candidate,skipped=skipped)
        try:result["limits"]=inspect_uncertainty(s,t,kind,model,cam)
        except FAIL as exc:result["reason"]=str(exc)
        return result
    return dict(keep,state="unresolved",reason="no_supported_fit",skipped=skipped)

def review(left,right,q,c,cam):
    position,rec=position_solve(left,right,q,c,cam)
    images=(left,right)
    prior=prior_response(images,q,c,cam,rec["current"])
    bank={}
    if position["found"] and "dimensions_mm" not in prior:
        seeds=supports(images,q,c,cam,rec)
        bank={k:dict(seed=s,result=estimate(images,q,c,s)) for k,s in seeds.items()}
    return position,decide(position,prior,cam,q.shape,bank),rec
