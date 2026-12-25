"""Conditional cuboid hypotheses and optical checks on a frozen stereo pair.

Three distinct states:
- an unchanged, already authorised v9 measurement,
- a diagnostic shape backed by the measured support,
- no shape. A diagnostic is never a substitute for a released measurement.
The PC solves six rigid coordinates. Q6 is read-only.
"""
import math
from silhouette_seed_v10 import (np,unpack,need,FAIL,seed,box_iou,bounds,project_jacobian,reliable)
from pose_start_v10 import begin
from local_radiance_v10 import fit
from contest_precision_v9 import budget,FACTOR
from contest_geometry_v9 import box_pose
from camera_envelope_v9 import sensitivity
from binocular_meter_v9 import conservative
from relief_pair_v10 import diagnostics
from stereo_location_v10 import distributed
from position_fit_v10 import solve as position_solve

METHOD="radiance_cuboid_10.1"

def prior_response(images,q,c,cam,first):
    if not first.get("valid"):return dict(reason="no_primary_fit")
    try:
        clean=np.where(reliable(q,c),q,65535).astype("<u2")
        return conservative(*images,clean,c,cam,first)
    except FAIL as exc:return dict(reason=str(exc) or type(exc).__name__)


def proposal_seeds(images,q,c,cam,rec):
    base=rec["options"]
    loc=rec["location"]
    prior=rec["current"]
    out={}
    for name in ("outline","observed"):
        if name in base:
            out[name]=base[name]["seed"]
            continue
        try:
            if name=="outline":out[name]=seed(images,q,c,cam,loc)
            elif prior.get("valid"):out[name]=begin(images,q,c,cam,prior)
        except FAIL:pass
    return out


def spans(q):
    a,b,h=q[3:6]
    need(min(a,b,h)>2.5 and np.isfinite(q).all(),"bad_spans")
    return np.array([max(a,b),min(a,b),h],float)


def posed(q,s,cam):
    n,b,_,coeff=unpack(s["table"])
    need(np.allclose(coeff,[cam[k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx")],
                     atol=1.e-9,rtol=0.),"wrong_camera")
    L,W,H=spans(q)
    a=dict(plane_n=n,plane_d=b,center_table_mm=q[:2],yaw_rad=q[2],dims_xy_mm=q[3:5],
           L_mm=L,W_mm=W,H_mm=H)
    return box_pose(a,cam)


def diffuse(diag):
    # Local SNR is measured separately in both cameras, without class labels.
    return diag["converged"] and all(v["contrast"]>=8.*v["roughness"] for v in diag["eyes"])


def photo_fits(images,seeds,local):
    out={}
    for name,s in seeds.items():
        try:
            q,stats=fit(images,s,background=local)
            out[name]=dict(q=q.tolist(),stats=stats)
        except FAIL as exc:out[name]=dict(reason=str(exc) or type(exc).__name__)
    return out


def choose(position,seeds,fits):
    """An image-derived seed is independent of the first meter's dimensions."""
    if not position["found"]:return None
    for name in ("outline","observed"):
        photo=fits.get(name,{})
        if "stats" in photo and diffuse(photo["stats"]):
            return name,"profile",photo["q"]
    if "observed" in seeds:
        return "observed","desk",seeds["observed"]["start"]
    return None


def check_photo(s,q,cam,model,diag,flat,proof,position):
    proposed=spans(q)
    z=model["xyz_mm"][2]
    check=budget(z)
    fb=cam["fx"]*cam["baseline_mm"]
    g=s["desk"]
    need(g.get("support",0.)>=.70 and g["correlation"]>=.8 and abs(g["shift_y_px"])<.5,"weak_desk")
    need(135.<z<4500. and min(proposed)*cam["fx"]/z>=5.,"unresolved_extent")
    need(distributed(proof) and proof["depth"]["coverage"]>=.50,"weak_common_support")
    need(box_iou(position["position"]["box"],proof["position"]["box"])>=.6,"misaligned_region")
    need(proof["position"]["area"]>=100 and proof["depth"]["positive"]>=.60,"weak_relief")
    need(.46<diag["blur"]<1.65 and min(diag["gains"])>0.,"unstable_psf")
    need(all(len(e["seam"]) and min(e["seam"])>=3. for e in diag["eyes"]),"weak_crease")
    need("stats" in flat and flat["stats"]["converged"],"no_radiance_control")
    dims=spans(flat["q"])
    closure=100.*abs(np.log(np.r_[proposed,np.prod(proposed)]/np.r_[dims,np.prod(dims)]))
    sigma=np.maximum(diag["sensitivity"],flat["stats"]["sensitivity"])
    table=g["sigma_px"]*100.*z/fb
    jitter=FACTOR*np.hypot(sigma,table*np.array([1.,1.,1.,3.]))
    total=closure+jitter
    need(np.isfinite(total).all() and min(total)>0,"undefined_uncertainty")
    camera=sensitivity(model,cam)
    return dict(limit_pct=check,conditional=bool(max(total)<check),
                stable_under_camera_excursions=bool(max(total+camera["worst_pct"])<check),
                radiance_change_pct=closure.tolist(),random_pct=jitter.tolist(),stress_pct=total.tolist(),
                calibration=camera)


def evaluate(images,q,c,cam,position,station,seeds,fits,controls=None):
    keep=dict(method=METHOD,field_verified=False)
    if "dimensions_mm" in station:
        return dict(keep,state="v9_retained",station=station)
    key=choose(position,seeds,fits)
    if key is None:return dict(keep,state="unresolved",reason="no_located_pose")
    name,kind,p=key
    seed_info=seeds[name]
    try:
        dims=spans(p)
        pose=posed(p,seed_info,cam)
        projected=np.array(pose["corners_px"])
        need(np.all(projected>=2.) and np.all(projected<=np.array(q.shape[::-1])-3.),"clipped_corners")
        overlap=box_iou(bounds(projected),position["position"]["box"])
        need(overlap>=.50,"insufficient_overlap")
        candidate=dict(source=name,model=kind,spans_mm=dims.tolist(),overlap=overlap,
                       volume_cm3=float(np.prod(dims)*.001),**pose)
    except FAIL as exc:
        return dict(keep,state="unresolved",reason=str(exc))
    out=dict(keep,state="diagnostic",candidate=candidate)
    if kind=="desk":return dict(out,reason="no_uniform_panel")
    try:
        proof=diagnostics(images,q,c,seed_info,p)
        if controls is None:controls=photo_fits(images,{name:seed_info},False)
        limits=check_photo(seed_info,p,cam,pose,fits[name]["stats"],controls.get(name,{}),proof,position)
        return dict(out,limits=limits)
    except FAIL as exc:return dict(out,reason=str(exc) or type(exc).__name__)


def review(left,right,q,c,cam):
    position,rec=position_solve(left,right,q,c,cam)
    images=(left,right)
    station=prior_response(images,q,c,cam,rec["current"])
    if not position["found"] or "dimensions_mm" in station:
        seeds,fits={},{}
    else:
        seeds=proposal_seeds(images,q,c,cam,rec)
        fits=photo_fits(images,seeds,True)
    return position,evaluate(images,q,c,cam,position,station,seeds,fits),rec
