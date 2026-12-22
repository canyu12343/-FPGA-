"""Explicit still exposure with an independent final optical fit.

Eight ordered pairs are checked before averaging luminance. All depth
certificates use the original Q6 of the indicated exposure. The body is
estimated anew on mean light and separately on the last raw exposure.
It must also pass a depth/occlusion check on the first exposure.
"""
import time
import numpy as np
from udp_contest_v9 import CLOCK
from . import burst,measure as m,precision_view as pv,recency
from .panels import need


def agree(a,b):
    """Maximum deviation after the best bijection of the two sets of corners.

    Table axes have no preferred ordering. Allow the four rotations and
    their reflections, while preserving top, bottom and all incidences.
    """
    def vertices(box):
        p=np.array([box["left"],box["right"]],float)
        need(p.shape==(2,8,2) and np.isfinite(p).all(),"invalid_projection")
        return p
    left,right=vertices(a),vertices(b)
    i=np.arange(8)
    options=[]
    for j in (i,(i&1)|((i&2)<<1)|((i&4)>>1)):
        for flip in (0,2,4,6):
            error=left-right[:,j^flip]
            xy=float(np.linalg.norm(error,axis=-1).max())
            q=float(abs(error[0,:,0]-error[1,:,0]).max())
            options.append((max(xy/2.,q/.5),xy,q))
    ratio,xy,q=min(options)
    need(ratio<=1.,"unstable_carton")
    return dict(vertex_px=xy,disparity_px=q,delta_mm=abs(
          np.asarray(a["dims"])-np.asarray(b["dims"])).tolist())


def valid(value):
    from . import side_measure as sm,visibility
    try:
        c=value["consensus"]
        src=c["samples"]
        signal=c["checks"]
        last=src[-1]
        if (len(src)!=8 or last!=value["frame"] or value["single_frame"] is not False or
                value["accuracy_verified"] is not False or value["inherited_dimensions"] is not False or
                value["engine"]!=pv.ENGINE or c["selection"]!="independent_lines" or
                len(signal)!=3 or c["optical"]!="mean_gray" or
                not (0.<=c["peak"]<=1. and 0.<=c["vertex_px"]<=2. and 0.<=c["disparity_px"]<=.5)):
            return False
        for i,f in enumerate(src):
            if any(f[k]!=last[k] for k in ("cal","generation","epoch")):return False
            if (last["id"]-f["id"])&0xffffffff!=7-i:return False
            if i:
                dt=(int(f["tick"])-int(src[i-1]["tick"]))&0xffffffffffffffff
                if not .025*CLOCK<dt<.045*CLOCK:return False
        if abs(c["capture_ms"]-1.e3*((int(last["tick"])-int(src[0]["tick"]))&0xffffffffffffffff)/CLOCK)>.0001:
            return False
        diff=abs(np.asarray(value["box"]["dims"])-np.asarray(c["last_dims"]))
        if diff.shape!=(3,) or not np.allclose(diff,c["delta_mm"],atol=1.e-6,rtol=0.):return False
        for check,f in zip(signal,(src[0],last,last),strict=True):
            if (check["frame"]!=f or not pv.solid_valid(check["depth_proof"],check["solid"]) or
                 not sm.exterior_ok(check["exterior"]) or not visibility.valid(check["visibility"]) or
                 visibility.blocked(check["visibility"])):return False
        return (signal[2]["depth_proof"]==value["depth_proof"] and
                value["box"]["accuracy_verified"] is False and
                len(c["independent"])==2 and all(x["converged"] is True and min(x["gains"])>0.
                for x in c["independent"]))
    except (IndexError,TypeError,ValueError,OverflowError,KeyError):return False


def checked(v,frame):
    return dict(frame=m.identity(frame),**{k:v[k] for k in ("depth_proof","solid","visibility","exterior")})


def solve(frames,geom):
    start=time.perf_counter()
    imgs,score=burst.guard(frames,geom)
    cam=m.camera(geom)
    first,last=frames[0],frames[-1]
    for f in frames:
        clip=f["certificate"]
        need(clip["loc_ok"] and not clip["loc_error"],"locator_error")
        geom.check(f)
    data=m.planes(last)
    endpoint=pv.solve(data,cam)
    bright=burst.observed(frames,imgs,light=True,depth=False)
    init=pv.surface_fit.initialize(bright,cam)
    estimate=pv.observation(bright,cam,init)
    solid=estimate["box"]
    distance=agree(solid,endpoint["box"])
    # Both checks use raw planes and the fused geometry. The endpoint
    # check in pv.observation uses identical raw Q6 plus confidence.
    initial=pv.verify(solid,m.planes(first),cam,init[0],init[1])
    ticks=(int(last["certificate"]["tick"])-int(first["certificate"]["tick"]))&0xffffffffffffffff
    obs=dict(samples=[m.identity(f) for f in frames],selection="independent_lines",peak=float(score),
        optical="mean_gray",capture_ms=ticks*1.e3/CLOCK,last_dims=endpoint["box"]["dims"],
        checks=[checked(initial,first),checked(endpoint,last),checked(estimate,last)],
        independent=[endpoint["stats"],estimate["stats"]],**distance)
    value=dict(box=solid,consensus=obs,engine=pv.ENGINE,depth_proof=estimate["depth_proof"],
        method="rigid",frame=m.identity(last),ms=(time.perf_counter()-start)*1.e3,
        single_frame=False,inherited_dimensions=False,accuracy_verified=False)
    need(valid(value),"bad_precision_evidence")
    return value


def take(pipe):
    from . import dashboard as d
    try:
        need(getattr(pipe,"precision_lines",False),"precise_unavailable")
        gen,ring,hz,counts=pipe.rx.read(time.perf_counter())
        need(not pipe.rx.closed and not pipe.rx.failure and not pipe.stop.is_set(),"unavailable")
        need(len(ring)>=8 and -.003<=time.perf_counter()-ring[-1]["seconds"]<.2,"missing_frames")
        frames=ring[-8:]
        f=frames[-1]
        value=solve(frames,pipe.geom)
        g,cur,_,_=pipe.latest()
        need(cur and not pipe.rx.closed and not pipe.rx.failure and not pipe.stop.is_set() and
             g==gen and cur["generation"]==f["generation"],"profile_change")
        pipe.geom.check(cur)
        need(cur["certificate"]["loc_ok"] and not cur["certificate"]["loc_error"],"locator_error")
        dt=(int(cur["certificate"]["tick"])-int(f["certificate"]["tick"]))&0xffffffffffffffff
        step=(cur["frame_id"]-f["frame_id"])&0xffffffff
        need((not step and m.identity(f)==m.identity(cur)) or
             0<step<=60 and .025*CLOCK<dt/step<.045*CLOCK,"discontinuity")
        need(not m.describe(cur)["dim"] and
             max(burst.change(f[k],cur[k]) for k in ("left","right"))<=1. and
             d.compatible(d.scene(f),d.scene(cur)) and recency.retain(f,cur,value),"moved_surface")
        now=time.perf_counter()
        age=now-f["seconds"]
        need(-.003<=now-cur["seconds"]<.3 and 0.<age<2.,"expired")
        value.update(key=d.tag(f),host_ms=1000*age,age_ms=1000*age)
        meta=d.info(pipe.geom,f,hz,pipe.hz,counts,now)
        meta.update(ok=True,live=True,available=True,source="rigid",shots=dict(rigid=value),
                    errors={},done={},active={})
        d.encode(meta)
        return meta,f["raw"]
    except m.NUMERIC as exc:return dict(ok=False,why=str(exc)[:90]),None
