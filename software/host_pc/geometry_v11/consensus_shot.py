"""Operator-triggered static parcel measurement without a blank reference.

Only the geometry solver sees temporally selected hardware disparities.
The UI, cloud, pixel query and final depth witness all use the unmodified
OSC9 exposure that ended the burst. No fallback to a different estimator.
"""
import time
from udp_contest_v9 import CLOCK, reliable
from . import burst, measure as m, recency
from .panels import need


def solve(frames,geom):
    start=time.perf_counter()
    images,score=burst.guard(frames,geom)
    last=frames[-1]
    for f in frames:
        c=f["certificate"]
        need(c["loc_ok"] and not c["loc_error"],"locator_error")
    geom.check(last)
    cam=m.camera(geom)
    data=burst.observed(frames,images,light=False,depth=True)
    retained=int(reliable(*data[2:]).sum())
    need(retained>0,"unconfirmed_planes")
    value=m.rigid(data,cam)
    box=value.get("box")
    need(box is not None,value.get("reason") or "no_supported_fit")
    proof=burst.last_supported(box,last,cam)
    elapsed=(int(last["certificate"]["tick"])-int(frames[0]["certificate"]["tick"]))&0xffffffffffffffff
    receipt=dict(samples=[m.identity(f) for f in frames],peak=float(score),retained=retained,
                 capture_ms=1.e3*elapsed/CLOCK,selection="q6_only")
    return dict(value,method="rigid",frame=m.identity(last),consensus=receipt,depth_proof=proof,
                ms=1.e3*(time.perf_counter()-start),single_frame=False,inherited_dimensions=False,
                accuracy_verified=False)


def take(pipe):
    from . import dashboard as d
    try:
        t=time.perf_counter()
        gen,ring,hz,counts=pipe.rx.read(t)
        need(not pipe.rx.closed and len(ring)>=8 and -.003<=t-ring[-1]["seconds"]<.2,"missing_frames")
        frames=ring[-8:]
        f=frames[-1]
        value=solve(frames,pipe.geom)
        g,cur,_,_=pipe.latest()
        need(cur and not pipe.rx.closed and g==gen and cur["generation"]==f["generation"],"profile_change")
        pipe.geom.identity(cur)
        need(cur["certificate"]["loc_ok"] and not cur["certificate"]["loc_error"],"locator_error")
        dt=(int(cur["certificate"]["tick"])-int(f["certificate"]["tick"]))&0xffffffffffffffff
        step=(cur["frame_id"]-f["frame_id"])&0xffffffff
        need((step==0 and m.identity(f)==m.identity(cur)) or
             (0<step<=300 and .025*CLOCK<dt/step<.045*CLOCK),"discontinuity")
        need(max(burst.change(f[e],cur[e]) for e in ("left","right"))<=1. and
             d.compatible(d.scene(f),d.scene(cur)) and recency.retain(f,cur,value),"moved_surface")
        now=time.perf_counter()
        age=now-f["seconds"]
        need(-.003<=now-cur["seconds"]<.3 and 0.<age<10.,"expired")
        value.update(key=d.tag(f),host_ms=age*1.e3,age_ms=age*1.e3)
        meta=d.info(pipe.geom,f,hz,pipe.hz,counts,now)
        meta.update(ok=True,live=True,available=True,source="rigid",shots=dict(rigid=value),
                    errors={},done={},active={})
        d.encode(meta)
        return meta,f["raw"]
    except m.NUMERIC as exc:
        return dict(ok=False,why=str(exc)[:90]),None
