"""Two purely geometric hypotheses. Original conservative estimate always has priority.

The second fit uses measured face boundaries and an independently witnessed
roof. It never reuses target dimensions from an earlier frame. All inputs are
rectified imagery, measured Q6/flags and fixed camera calibration.
"""
from workstation_depth_v9 import np,cv2
from contest_measure_v9 import (sensor_input,validate,camera_ok,sample_id,box_pose,screen,decide,
                                verify as verify_primary,math,time)
from panel_policy_v9 import accept,POLICY,verify as verify_panels
from panel_measure_v9 import estimate
from surface_sparse_v9 import locate
from udp_contest_v9 import reliable

FAIL=(ValueError,np.linalg.LinAlgError,cv2.error,FloatingPointError)


def conservative(left,right,q,c,cam,m):
    from support_refit_v9 import diagnostic
    guard=screen(m,q.shape)
    if "reason" in guard:return dict(reason=guard["reason"])
    try:stage=diagnostic(left,right,q,c,cam,m)
    except FAIL:return dict(reason="no_registered_support")
    fit,quality=decide(m,stage,cam,q.shape)
    if fit is None:return dict(reason=quality["reason"])
    dims=[fit[k] for k in ("L_mm","W_mm","H_mm")]
    verify_primary(quality,dims,cam)
    return dict(dimensions_mm=dims,volume_cm3=math.prod(dims)/1000.,quality=quality,**box_pose(fit,cam))


def solve(left,right,q,c,cam,numeric="cached",*,trace=None):
    from metrology_v9 import measure_box_v9
    q=np.where(reliable(q,c),q,65535).astype("<u2")
    start=time.perf_counter()
    try:
        m=measure_box_v9(left,right,q,conf_u8=c,numeric=numeric,**cam)
        a=conservative(left,right,q,c,cam,m)
    except FAIL as exc:
        # A numerical or implementation failure cannot authorize a second branch.
        return dict(reason=str(exc) or type(exc).__name__)
    if trace is not None:
        trace.update(initial=a,initial_ms=(time.perf_counter()-start)*1000,first=m)
    if "dimensions_mm" in a:return a
    try:
        # This is an independent occupancy check on exactly the frame/burst
        # used by the solver. No asynchronous display box is accepted as input.
        loc=locate(q,c,cam,(left,right))
        if trace is not None:trace["location"]=loc
        if not loc["found"]:return dict(a,panel_reason="no_verified_location")
        desk=(m["plane_n"],m["plane_d"],m["desk_noise_px"]) if m.get("valid") else None
        secondary=estimate(left,right,q,c,cam,desk)
        if trace is not None:trace["panel"]=secondary
        return accept(secondary,loc,cam,q.shape,a["reason"])
    except FAIL as exc:return dict(a,panel_reason=str(exc) or type(exc).__name__)


def verify_result(r,cam):
    q=r["quality"]
    if q.get("policy")==POLICY:
        verify_panels(q,r["dimensions_mm"],cam,r)
    else:verify_primary(q,r["dimensions_mm"],cam)


def measure(frames,lock,*,numeric="cached"):
    if lock is None or not lock.profile.calib_id:raise ValueError("uncalibrated")
    if numeric not in ("reference","cached"):raise ValueError("offline_only_kernel")
    lock.check()
    start=time.perf_counter()
    camera_ok(lock.cam)
    validate(frames,lock.profile)
    f=frames[-1]
    out=dict(source="OSC9",numeric=numeric,calib_id=f["calib_id"],first=frames[0]["frame_id"],last=f["frame_id"],
             n=len(frames),tick=f["certificate"]["tick"],fingerprints=[a["crc32"] for a in frames],
             frame_keys=[sample_id(a) for a in frames],field_verified=False,policy=POLICY)
    try:
        left,right,q,c,motion=sensor_input(frames)
        if motion is not None:out["motion"]=motion
        response=solve(left,right,q,c,lock.cam,numeric)
        if "dimensions_mm" in response:verify_result(response,lock.cam)
        out.update(response)
    except FAIL as exc:
        out["reason"]=str(exc) or type(exc).__name__
    lock.check()
    out["solver_ms"]=(time.perf_counter()-start)*1000
    return out
