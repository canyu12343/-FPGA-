"""Additional diagnostic only where two Q6-confirmed panels constrain the pose."""
from .profiled_panels import refine,need,FAIL,np
from shape_policy_v10 import assess,signature,sensitivity,budget
from guarded_shape_v10 import screen
from lazy_geometry_v10 import infer

METHOD="v10-profiles-two-faces-1"

def applicable(shape):
    c=shape.get("candidate",{})
    return (shape["state"]=="diagnostic" and c.get("basis")=="registered" and
            c.get("model") in ("joint","border") and c.get("source") in ("surface","edges"))

def compare(position,shape,cam,size,record,entry):
    need(not shape["field_verified"] and "station" not in shape and position["found"],"primary_decision")
    need("q" in entry,entry.get("reason","no_support"))
    h=entry["stats"]
    info=entry["obs"]
    axes={t["axis"] for t in info}
    need(len(axes)>=2 and len(h["residuals"])==len(info),"single_panel")
    need(all(t["rho"]>=.80 and t["q6_fraction"]>=.62 and t["measured"]>=60 for t in info),"weak_match")
    need(max(map(abs,h["residuals"]))<=3.,"face_conflict")
    need(.46<h["blur"]<1.65 and h["converged"] and h["moved"]<=5.,"not_converged")
    need(min(h["gains"])>0. and min(h["lines"])>=20,"one_eye")
    support=entry.get("proof",{})
    need(support.get("distributed") and support["depth"]["coverage"]>=.40,"limited_support")
    model=assess(position,cam,size,record,entry)
    orig=shape["candidate"]
    old=np.asarray(orig["spans_mm"])
    new=signature(entry["q"])
    gap=100.*np.abs(np.log(new/np.r_[old,np.prod(old)]))
    sigma=np.asarray(h["sensitivity"])
    need(np.isfinite(np.r_[gap,sigma]).all() and np.min(sigma)>0.,"invalid_uncertainty")
    z=model["xyz_mm"][2]
    desk=record["desk"]["sigma_px"]*100.*z/(cam["fx"]*cam["baseline_mm"])
    spread=gap+np.hypot(sigma,desk*np.array([1.,1.,1.,3.]))
    optics=sensitivity(model,cam)
    limits=dict(faces=sorted(axes),comparison=orig["model"],limit_pct=budget(z),
                change_pct=gap.tolist(),local_pct=sigma.tolist(),desk_pct=float(desk),
                sensitivity_pct=spread.tolist(),calibration=optics,
                conditional=False,stable_under_camera_excursions=False,questions=["unverified_profile"])
    candidate=dict(model,model="rims",source=orig["source"],basis="multiface")
    return dict(method=METHOD,candidate=candidate,state="diagnostic",field_verified=False,
                reason="inspection_only",limits=limits,
                audit=dict(previous=shape,decision="multiface",stats=h,faces=info))

def select(position,shape,cam,size,bank,solutions):
    if not applicable(shape):return shape,"out_of_scope"
    src=shape["candidate"]["source"]
    try:
        new=compare(position,shape,cam,size,bank[src]["seed"],solutions[src]["rims"])
        return new,"multiface"
    except FAIL as exc:return shape,str(exc) or type(exc).__name__

def review(left,right,q,c,cam):
    pos,shape,rec,bank=infer(left,right,q,c,cam)
    initial=screen(pos,shape,rec["current"],cam,q.shape)
    if not applicable(initial):return pos,initial,rec,dict(decision="out_of_scope")
    src=initial["candidate"]["source"]
    b=bank[src]
    extra=refine((left,right,q,c),b["seed"],b["result"],False)
    shape,route=select(pos,initial,cam,q.shape,bank,{src:dict(rims=extra)})
    return pos,shape,rec,dict(decision=route,source=src)
