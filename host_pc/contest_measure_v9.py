"""Live OSC9 cuboid solver. The historical geometry module stays read-only for replay."""
from contest_geometry_v9 import box_pose,camera_ok
from contest_record_v9 import sample_id
from contest_decision_v9 import POLICY,decide,verify
from contest_precision_v9 import screen
from udp_contest_v9 import reliable,CLOCK
import math,time
import numpy as np
import cv2


def validate(frames,profile):
    if len(frames) not in (1,8):raise ValueError("burst_length")
    for i,f in enumerate(frames):
        if (f["calib_id"],f["cfg_epoch"],f["width"],f["height"],f["flags"],f["frac"])!=(
            profile.calib_id,profile.epoch,640,480,profile.flags|1,6):
            raise ValueError("wrong_profile")
        c=f["certificate"]
        if (abs(f["dline"])>1 or min(c["line_l"],c["line_r"])<16 or abs(c["line_l"]-c["line_r"])>4
                or abs(c["dt_cyc"])>min(c["line_l"],c["line_r"])):
            raise ValueError("out_of_sync")
        if i:
            prev=frames[i-1]
            interval=(c["tick"]-prev["certificate"]["tick"])&0xffffffffffffffff
            if (prev["generation"]!=f["generation"] or (f["frame_id"]-prev["frame_id"])&0xffffffff!=1
                    or not 0<interval<.09*CLOCK or not 0<f["seconds"]-prev["seconds"]<.09):
                raise ValueError("frame_gap")
        if any(f[name].shape!=(480,640) or f[name].dtype!=dtype for name,dtype in
               (("left","u1"),("right","u1"),("disp_q","<u2"),("conf","u1"))):
            raise ValueError("wrong_raster")


def sensor_input(frames):
    from temporal_v7 import fuse_depth
    def masked(f):
        d=f["disp_q"]
        return np.where(reliable(d,f["conf"]),d,65535).astype("<u2")
    f=frames[-1]
    conf=f["conf"]
    if len(frames)==1:return f["left"],f["right"],masked(f),conf,None
    views=np.asarray([(a["left"],a["right"]) for a in frames])
    (left,right),motion,q=fuse_depth(views,np.stack([masked(a) for a in frames]),return_pair=True)
    if np.any((q!=65535)&~reliable(f["disp_q"],conf)):raise ValueError("unobserved_depth")
    return left,right,q,np.where(q==65535,0,conf).astype("u1"),motion


def solve(left,right,q,conf,cam,numeric):
    from metrology_v9 import measure_box_v9
    from support_refit_v9 import diagnostic
    first=measure_box_v9(left,right,q,conf_u8=conf,numeric=numeric,**cam)
    guard=screen(first,q.shape)
    if "reason" in guard:return dict(reason=guard["reason"])
    try:
        stage=diagnostic(left,right,q,conf,cam,first)
    except (ValueError,np.linalg.LinAlgError,cv2.error):
        return dict(reason="no_registered_support")
    fit,quality=decide(first,stage,cam,q.shape)
    if fit is None:return dict(reason=quality["reason"])
    dims=[fit[k] for k in ("L_mm","W_mm","H_mm")]
    verify(quality,dims,cam)
    return dict(dimensions_mm=dims,volume_cm3=math.prod(dims)/1000.,quality=quality,**box_pose(fit,cam))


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
        left,right,q,conf,motion=sensor_input(frames)
        if motion is not None:out["motion"]=motion
        out.update(solve(left,right,q,conf,lock.cam,numeric))
    except (ValueError,FloatingPointError,np.linalg.LinAlgError) as exc:
        out["reason"]=str(exc) or type(exc).__name__
    except cv2.error:
        out["reason"]="invalid_optical_solution"
    lock.check()
    out["solver_ms"]=(time.perf_counter()-start)*1000
    return out
