"""Optional static receiver path. The live point sample and cloud are never temporally filled."""
import time
import numpy as np
from udp_contest_v9 import reliable,CLOCK
from temporal_v7 import fuse_depth
from .measure import camera,planes,identity,NUMERIC,rigid


def order(frames):
    if len(frames)!=8:raise ValueError("eight_native_frames_required")
    def sensor(v):return (v["calib_id"],v["cfg_epoch"],v["generation"],v["width"],v["height"],v["flags"])
    if len({sensor(v) for v in frames})!=1:raise ValueError("profile_change")
    for a,b in zip(frames,frames[1:]):
        dt=(b["certificate"]["tick"]-a["certificate"]["tick"])&0xffffffffffffffff
        if ((b["frame_id"]-a["frame_id"])&0xffffffff)!=1 or not CLOCK*.025<dt<CLOCK*.045:
            raise ValueError("discontinuity")


def consensus(frames,geom):
    order(frames)
    for f in frames:geom.identity(f)
    q=np.stack([np.where(reliable(f["disp_q"],f["conf"]),f["disp_q"],np.uint16(65535))
                for f in frames])
    images=np.array([(f["left"],f["right"]) for f in frames])
    imgs,motion,fused=fuse_depth(images,q,return_pair=True)
    anchor=frames[-1]
    use=fused!=65535
    if np.any(use&~reliable(anchor["disp_q"],anchor["conf"])):raise ValueError("missing_current_support")
    # The retained median must be a value actually emitted in the burst.
    if np.any(use&~(q==fused).any(axis=0)):raise ValueError("non_hardware_code")
    conf=np.where(use,anchor["conf"],np.uint8(0))
    out=(*imgs,fused,conf)
    for x in out:x.flags.writeable=False
    return out,dict(motion=motion,fused_points=int(use.sum()),
                    retained=float(use.sum()/max(1,np.count_nonzero(q[-1]!=65535))),
                    captured_ms=1000*((anchor["certificate"]["tick"]-frames[0]["certificate"]["tick"])&
                                      0xffffffffffffffff)/CLOCK)


def compare(frames,geom,solver=rigid):
    start=time.perf_counter()
    try:
        data,detail=consensus(frames,geom)
        out=dict(solver(data,camera(geom)),gate=detail)
    except NUMERIC as exc:
        out=dict(reason=str(exc)[:128],state="rejected")
    return dict(out,method="static8",frames=[identity(f) for f in frames],accuracy_verified=False,
                ms=1000*(time.perf_counter()-start))
