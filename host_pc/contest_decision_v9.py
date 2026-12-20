"""OSC9 observation-only consistency checks for a table-supported rigid cuboid.

No image truth, object dimensions or nominal distance are inputs to this policy.
The numerical envelope is a veto with a model-dependent interpretation. It
cannot bound unknown systematic errors in calibration or guarantee accuracy.
"""
from contest_precision_v9 import FACTOR,AXES,budget,screen
import math

POLICY="osc9-desk-closure-1"


def vector(seq,count,*,positive=False):
    x=tuple(map(float,seq))
    if len(x)!=count or any(not math.isfinite(t) or (positive and t<=0) for t in x):
        raise ValueError("missing_precision")
    return x


def dimensions(q):
    a,b,h=vector(q,6)[3:]
    if min(a,b,h)<=3:raise ValueError("invalid_dimensions")
    return [max(a,b),min(a,b),h]


def limits(dims,inputs):
    """Derive the veto again from the stored, measured quantities.

    The desk uncertainty is in disparity units. A change in common scene
    scale appears three times in volume. The angular bound allows opposite
    corners to carry the height constraint when one face is occluded. It is
    a sensitivity to the change in desk normal, not a measured height error.
    """
    L,W,H=vector(dims,3,positive=True)
    if not L>=W>3 or H<=3:raise ValueError("invalid_dimensions")
    a,b,c=vector(inputs["transport_mm"],3,positive=True)
    if not a>=b>3 or c<=3:raise ValueError("invalid_transport")
    z0,z,fb=vector((inputs["initial_depth_mm"],inputs["depth_mm"],inputs["fb"]),3,positive=True)
    initial=vector(inputs["initial_sigma_pct"],4,positive=True)
    optical=vector(inputs["refit_sigma_pct"],4,positive=True)
    sp,tilt,dy=vector((inputs["desk_sigma_px"],inputs["tilt_deg"],inputs["vertical_px"]),3)
    if not (sp>0 and 0<=tilt<=1.5 and abs(dy)<.5):raise ValueError("unreliable_desk")
    cov,support,blur,gain,regions,observed,top=vector(
        [inputs[k] for k in ("coverage","support","blur","min_gain","regions","measured","roof")],7)
    if not (.5<=cov<=1 and .60<support<=1 and 20<=top<=observed and observed>=40):
        raise ValueError("raw_depth")
    if not (.46<blur<1.6 and gain>0 and 6<=regions<=24):raise ValueError("independent_support")
    limit=min(budget(z0),budget(z))
    scale=100.*sp*max(z0,z)/fb
    base=100.*math.sin(math.radians(tilt))
    angular=[base*H/L,base*H/W,base*math.hypot(L,W)/H]
    # The volume screen includes the full height excursion. Width and length
    # are already tested separately. Do not treat this as a coverage interval.
    angular.append(angular[-1])
    closure=[abs(math.log(x/y))*100. for x,y in zip((a,b,c,a*b*c),(L,W,H,L*W*H))]
    noise=[FACTOR*math.hypot(max(x,y),scale*(3 if i==3 else 1))
           for i,(x,y) in enumerate(zip(initial,optical))]
    # Both the change of support normal and the two estimates on the corrected
    # desk probe the same instability. Use the worse, not two independent votes.
    stress=[n+max(t,d) for n,t,d in zip(noise,angular,closure)]
    vector(stress,4,positive=True)
    index=max(range(4),key=lambda k:stress[k])
    return dict(axes=list(AXES),threshold_pct=limit,random_pct=noise,tilt_pct=angular,
                closure_pct=closure,stress_pct=stress,limiting=AXES[index],within=stress[index]<limit)


def inputs_for(primary,stage,cam):
    pre=primary["fit"]
    desk=stage["desk"]
    samples=stage["observed"]
    opt=stage["optical"]
    return dict(initial_depth_mm=float(pre["observed_depth"]["depth_mm"]),depth_mm=float(samples["depth_mm"]),
                fb=float(cam["fx"]*cam["baseline_mm"]),transport_mm=dimensions(stage["transport"]),
                initial_sigma_pct=list(pre["statistics"]["sigma_pct"]),refit_sigma_pct=list(opt["sigma_pct"]),
                desk_sigma_px=desk["sigma_px"],tilt_deg=desk["movement_deg"],vertical_px=desk["shift_y_px"],
                coverage=samples["coverage"],support=samples["support"],blur=opt["sigma"],
                min_gain=min(vector(opt["gains"],2)),regions=desk["regions"],
                measured=samples["valid_px"],roof=samples["top_points"])


def decide(primary,stage,cam,shape):
    """Return a new geometry only if origin, depth, support and closure all pass."""
    guard=screen(primary,shape)
    if "reason" in guard:return None,dict(reason=guard["reason"])
    if "q" not in stage:return None,dict(reason="no_registered_support")
    values=inputs_for(primary,stage,cam)
    q=vector(stage["q"],6)
    dims=dimensions(q)
    if dims[1]*cam["fx"]/values["depth_mm"]<5:return None,dict(reason="unresolved_width")
    envelope=limits(dims,values)
    if not envelope["within"]:
        return None,dict(reason="support_sensitivity")
    result=dict(plane_n=stage["normal"],plane_d=stage["distance_mm"],center_table_mm=list(q[:2]),
                yaw_rad=q[2],dims_xy_mm=list(q[3:5]),L_mm=dims[0],W_mm=dims[1],H_mm=q[5])
    return result,dict(policy=POLICY,inputs=values,envelope=envelope,conditional=True)


def verify(quality,dims,cam=None):
    """Offline consistency check. This does not establish physical correctness."""
    if (quality.get("policy")!=POLICY or quality.get("conditional") is not True
            or set(quality)!={"policy","conditional","inputs","envelope"}):
        raise ValueError("unknown_metrology_policy")
    v=quality["inputs"]
    if cam and not math.isclose(v["fb"],cam["fx"]*cam["baseline_mm"],rel_tol=1.e-10):
        raise ValueError("precision_camera")
    if cam and dims[1]*cam["fx"]/v["depth_mm"]<5:raise ValueError("unresolved_width")
    env=limits(dims,v)
    if not env["within"] or env!=quality["envelope"]:raise ValueError("unsafe_geometry")

