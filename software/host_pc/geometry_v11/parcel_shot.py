"""Explicit eight-exposure carton measurement; never a live overlay.

Only geometry is combined. Neither raw pixel readout nor the point cloud sees
a temporal disparity. A cluster is usable only with its own final exposure.
"""
from collections import deque
from itertools import combinations
import threading
import time
import numpy as np
from udp_contest_v9 import CLOCK,reliable
from . import burst,carton_now,facet_edges,fixed_session,measure as m,parcel_native,parcel_route,recency
from .panels import need


def links(boxes):
    """Bind corresponding vertices in both eyes and in Q6 disparity units."""
    xy=np.asarray([[b["left"],b["right"]] for b in boxes])
    need(xy.shape==(len(boxes),2,8,2) and np.isfinite(xy).all(),"invalid_cuboid")
    gap=xy[:,None]-xy[None]
    image=np.sqrt((gap*gap).sum(-1)).max(axis=(-2,-1))
    disp=np.abs(gap[:,:,0,:,0]-gap[:,:,1,:,0]).max(-1)
    return (image<=2.)&(disp<=.5)


def consensus(boxes):
    """Require a complete-link majority. Exclude transitive A-B-C chains."""
    need(len(boxes)==8 and boxes[-1] is not None,"missing_last_model")
    ids=[i for i,b in enumerate(boxes) if b is not None]
    need(len(ids)>=6,"few_cartons")
    matrix=links([boxes[k] for k in ids])
    # A unique largest compatible set prevents tie-breaking between
    # two mutually incompatible versions of the last pose.
    for n in range(len(ids),5,-1):
        good=[]
        for prev in combinations(range(len(ids)-1),n-1):
            ix=(*prev,len(ids)-1)
            if matrix[np.ix_(ix,ix)].all():
                good.append([ids[i] for i in ix])
        need(len(good)<=1,"ambiguous_consensus")
        if good:return good[0]
    raise ValueError("unstable_carton")


def rigid_center(boxes,cam):
    """Fit one frame basis, three spans, and a measured front-face center.

    Native vertex bits are (up, front span, depth). Do not sort each pair
    before fitting or conflate two sides of a nearly square parcel.
    """
    pts=np.asarray([b["corners"] for b in boxes],np.float64)
    need(pts.shape==(len(boxes),8,3) and np.isfinite(pts).all(),"invalid_cuboid")
    edges=pts[:,[1,2,4]]-pts[:,:1]
    sizes=np.linalg.norm(edges,axis=-1)
    need(sizes.min()>0.,"invalid_cuboid")
    axes=edges/sizes[...,None]
    need((np.linalg.det(axes)>.999).all(),"inconsistent_sides")
    left,s,right=np.linalg.svd(np.median(axes,axis=0))
    basis=left@right
    need(s.min()>.95 and np.linalg.det(basis)>.999 and
         np.min((axes*basis).sum(-1))>.99,"different_faces")
    extents=np.median(sizes,axis=0)
    front=np.median(pts[:,:4].mean(1),axis=0)
    mask=np.array([[(i&1)-.5,((i>>1)&1)-.5,i>>2] for i in range(8)])
    model=m.geometry(extents[[1,2,0]],(mask*extents)@basis+front,cam)
    need(links([*boxes,model])[-1].all(),"unstable_carton")
    return model


class Exposures:
    """Short numeric cache, private to one validated workstation.

    A static request may share the EXACT fit already computed for an exposure
    in its input ring. Never identify a measurement by sequence number alone.
    No optical buffers, encoded images or point clouds are retained here.
    """
    def __init__(self,*,crease=False,roof=False,clock=time.perf_counter):
        self.clock=clock
        self.engine="native_boundary"
        self.live=parcel_route.solve
        self.single=lambda meta,raw:parcel_native.analyze(meta,raw,5)
        if crease or roof:
            from functools import partial
            from . import crease_native
            if not crease_native.attach():raise RuntimeError("build the optical side kernel")
            self.engine="native_roof" if roof else "native_crease"
            self.live=partial(crease_native.solve,roof=roof)
            self.single=partial(crease_native.camera,roof=roof)
        self.lock=threading.Lock()
        self.values=deque(maxlen=10)

    @staticmethod
    def key(gen,frame,cam,raw):
        return (gen,id(raw),tuple(frame[k] for k in ("generation","epoch","cal","id","tick","crc")),
                tuple(cam[k] for k in m.PARAMS))

    def __call__(self,meta,raw):
        result=self.live(meta,raw)
        # The full-frame optical branch is not a native height observation.
        if (not meta["dim"] and meta["loc_ok"] and not meta["loc_error"] and
                result.get("engine")==self.engine):
            key=self.key(meta["rx_generation"],meta["frame"],meta["cam"],raw)
            with self.lock:self.values.append((key,self.clock(),result))
        return result

    def matching(self,gen,cam,frames):
        now=self.clock()
        with self.lock:
            known={k:v for k,t,v in self.values if 0<=now-t<.30}
        return [known.get(self.key(gen,m.identity(f),cam,f["raw"])) for f in frames]


def select_roi(frames,box):
    """Same temporal order statistic, confined to every ray used by depth_proof."""
    uv=np.asarray(box["left"])
    x0,y0=np.floor(uv.min(0)).astype(int)
    x1,y1=np.ceil(uv.max(0)).astype(int)
    roi=np.s_[y0:y1,x0:x1]
    crops=[{k:f[k][roi] for k in m.PLANES} for f in frames]
    *_,values,conf=burst.observed(crops,None,light=False,depth=True)
    q=np.full(frames[-1]["disp_q"].shape,65535,np.uint16)
    c=np.zeros(q.shape,np.uint8)
    q[roi]=values
    c[roi]=conf
    q.flags.writeable=c.flags.writeable=False
    return (frames[-1]["left"],frames[-1]["right"],q,c),int(reliable(values,conf).sum())


def fit(values,cam,frames):
    boxes=[a.get("box") for a in values]
    ix=consensus(boxes)
    chosen=[boxes[i] for i in ix]
    solid=rigid_center(chosen,cam)
    # The independent endpoint is decisive. The temporal Q6 support
    # is an additional veto, never a replacement for missing pixels.
    data=m.planes(frames[-1])
    selected,retained=select_roi(frames,solid)
    proof=fixed_session.depth_proof(solid,data,cam)
    additional=fixed_session.depth_proof(solid,selected,cam)
    obs=carton_now.front(np.array(solid["corners"])[[0,2,3,1]],data,cam)
    top=facet_edges.lid(solid,data,cam)
    need(top["agree"]>=max(20,.2*top["known"]) and top["cells"]>=4 and
         top["rear_cells"]>=2 and top["farther"]>.30,"unverified_rear")
    sizes=np.array([v["dims"] for v in chosen])
    detail=dict(indices=ix,retained=retained,independent=len(chosen),last_dims=boxes[-1]["dims"],
                span_mm=np.ptp(sizes,axis=0).tolist(),selected_proof=additional)
    return dict(box=solid,depth_proof=proof,lid=top,**obs),detail


def solve(frames,geom,*,source=None,gen=None):
    start=time.perf_counter()
    _,score=burst.guard(frames,geom)
    cam=m.camera(geom)
    last=frames[-1]
    for f in frames:
        c=f["certificate"]
        need(c["loc_ok"] and not c["loc_error"],"locator_error")
    geom.check(last)
    meta=dict(cam=cam,dim=False,loc_ok=True,loc_error=False)
    # Validate movement, sequence and payload before sharing any work.
    values=source.matching(gen,cam,frames) if isinstance(source,Exposures) else [None]*len(frames)
    matched=sum(v is not None for v in values)
    for i in reversed(range(len(frames))):
        if values[i] is None:
            values[i]=(source.single(meta,frames[i]["raw"]) if isinstance(source,Exposures)
                       else parcel_native.analyze(meta,frames[i]["raw"],5))
        if isinstance(source,Exposures):need(values[i]["engine"]==source.engine,"different_profile")
        if i==7:need(values[7].get("box") is not None,"missing_last_model")
    value,detail=fit(values,cam,frames)
    ticks=(int(last["certificate"]["tick"])-int(frames[0]["certificate"]["tick"]))&0xffffffffffffffff
    obs=dict(samples=[m.identity(f) for f in frames],selection="carton_rigid",peak=float(score),
             shared=matched,solver=values[-1]["engine"],
             folds_verified=sum(values[k].get("roof_mode")=="recovered" for k in detail["indices"]),
             corrected=sum("edges" in values[k] for k in detail["indices"]),capture_ms=1.e3*ticks/CLOCK,**detail)
    return dict(value,method="rigid",engine="carton_rigid",consensus=obs,frame=m.identity(last),
                ms=1.e3*(time.perf_counter()-start),single_frame=False,
                inherited_dimensions=False,accuracy_verified=False)


def take(pipe):
    """Return only the eight-exposure record and untouched last payload."""
    from . import dashboard as d
    try:
        need(parcel_native.LIB is not None and getattr(pipe,"parcel_solver",None) is not None,
             "carton_unavailable")
        start=time.perf_counter()
        while True:
            t=time.perf_counter()
            gen,ring,hz,counts=pipe.rx.read(t)
            need(not pipe.rx.closed and not pipe.rx.failure,"unavailable")
            if len(ring)>=8 and -.003<=t-ring[-1]["seconds"]<.2:break
            need(t-start<.55 and not pipe.stop.wait(.012),"missing_frames")
        frames=ring[-8:]
        f=frames[-1]
        value=solve(frames,pipe.geom,source=pipe.parcel_solver,gen=gen)
        g,cur,_,_=pipe.latest()
        need(cur and not pipe.rx.closed and not pipe.rx.failure and g==gen and
             cur["generation"]==f["generation"],"profile_change")
        pipe.geom.identity(cur)
        need(cur["certificate"]["loc_ok"] and not cur["certificate"]["loc_error"],"locator_error")
        dt=(int(cur["certificate"]["tick"])-int(f["certificate"]["tick"]))&0xffffffffffffffff
        step=(cur["frame_id"]-f["frame_id"])&0xffffffff
        need((step==0 and m.identity(f)==m.identity(cur)) or
             (0<step<=60 and .025*CLOCK<dt/step<.045*CLOCK),"discontinuity")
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
    except m.NUMERIC as exc:
        return dict(ok=False,why=str(exc)[:90]),None
