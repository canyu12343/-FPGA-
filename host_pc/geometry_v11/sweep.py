"""Causal multi-view measurement of a carton on a fixed desk.

An accepted instantaneous optical fit is mandatory on every update. The
pool never supplies an estimate when that measurement failed. Historical
entries store reduced normal equations and identities only. The result
is a same-parcel estimate, not an independent measurement of this frame.
"""
from collections import deque
import numpy as np
from . import measure as m,follow,moving_fit as motion,current_shape,in_frame_fit,table_native
from .silhouette import contour,equation
from .panels import need

METHODS=("median","schur","edges")


def reduce(H,g,shape):
    """Eliminate the per-exposure 2D location and yaw, retain the three spans."""
    need(H.shape==(6,6) and g.shape==(6,) and shape.shape==(3,),"profile_size")
    need(np.linalg.cond(H)<1.e7,"invisible_span")
    A,B=H[:3,:3],H[:3,3:]
    xy=np.linalg.solve(A,np.column_stack((B,g[:3])))
    S=H[3:,3:]-B.T@xy[:,:3]
    S=(S+S.T)*.5
    need(np.linalg.eigvalsh(S).min()>0.,"singular_spans")
    return S,S@shape+g[3:]-B.T@xy[:,3],xy


def evidence(frame,pose,data,fixed):
    state=frame.project(pose)
    if fixed:
        need(fixed.frame is frame,"desk_mismatch")
        return tuple(current_shape.detect(a,b,c,d) for a,b,c,d in
                     zip(data[:2],fixed.cal,state["uv"],fixed.tables,strict=True))
    return tuple(in_frame_fit.acquire(a,b) for a,b in zip(data[:2],state["uv"],strict=True))


def normal(state,obs):
    systems=np.zeros((2,6,7))
    for i,v in enumerate(obs):
        J,r,w,line=equation(v,state["uv"][i],state["d"][i])
        ok=(w>0)&(abs(r)<.85)
        need(np.mean(ok)>=.5 and sum(np.bincount(line[ok])>=4)>=4 and
             np.median(abs(r[w>0]))<.5,"unsupported_outline")
        # Model A gives each ray the optical weight used by the solver.
        # Model B limits independent support to one strip per edge per eye.
        counts=np.bincount(line,weights=(w>0).astype(float))
        inverse=w/np.maximum(counts[line],1.)
        z=np.column_stack((J,r))
        systems[0]+=(J.T*w)@z
        systems[1]+=(J.T*inverse)@z
    return systems


def lift(item,new_dims,key):
    # The new span estimate changes image placement. Update this frame's
    # translation and yaw conditionally, never move it to the mean pose.
    current=item["p"]
    xy=item["factors"][key][2]
    return np.r_[current[:3]+xy[:,3]-xy[:,:3]@(new_dims-current[3:]),new_dims]


def combine(items,method):
    need(method in METHODS and len(items)>=2,"history")
    if method=="median":return np.median(np.stack([r["p"][3:] for r in items]),axis=0)
    n=np.zeros((3,3))
    r=np.zeros(3)
    for f in items:
        S,t,_=f["factors"][method]
        n+=S
        r+=t
    need(np.linalg.cond(n)<1.e7,"singular_views")
    return np.linalg.solve(n,r)


class Window:
    """Retain at most 24 completed measurements, roughly 0.8 s at 30 Hz."""
    def __init__(self,geom,frame,seed,fixed=None):
        self.geom=geom
        self.frame=frame
        self.fixed=fixed
        self.seed=dict(seed)
        self.records=deque(maxlen=24)
        self.last=self.seed
        self.failed=False

    def clear(self):
        self.records.clear()
        self.failed=True

    def append(self,f,measurement):
        need(not self.failed,"lost")
        self.failed=True
        self.geom.identity(f)
        stamp=m.identity(f)
        follow.link(self.last,stamp)
        need(measurement["frame"]==stamp and measurement["source_frame"]==self.seed and
             measurement.get("inherited_dimensions") is False and
             measurement.get("accuracy_verified") is False and not measurement.get("pooled") and
             measurement.get("box") and measurement["depth_proof"]["cells"]>=4 and
             f["certificate"]["loc_ok"] and not f["certificate"]["loc_error"],"no_new_measurement")
        data=m.planes(f)
        p=motion.coordinates(self.frame,measurement["box"],
                             self.records[-1]["p"] if self.records else np.zeros(6))
        start=self.frame.project(p)
        need(max(abs(start["points"].mean(0)-measurement["box"]["xyz"]))<.01,"detached_pose")
        uv=start["uv"]
        need(np.min(uv)>6 and np.max(uv-data[0].shape[::-1])<-7,"clipped_stereo")
        if self.records:
            prev=self.frame.project(self.records[-1]["p"])["uv"]
            need(np.max(np.linalg.norm(prev-uv,axis=2))<=12.,"parcel_changed")
        table_native.witness(measurement["box"],data,self.frame.camera)
        reads=evidence(self.frame,p,data,self.fixed)
        systems=normal(start,reads)
        entry=dict(p=p,frame=stamp,factors={k:reduce(z[:,:6],z[:,6],p[3:])
                      for k,z in zip(("schur","edges"),systems,strict=True)})
        self.records.append(entry)
        self.last=stamp
        self.failed=False
        return stamp,data,reads,uv

    def solve(self,view,method):
        stamp,data,readings,before=view
        need(not self.failed and stamp==self.last,"stale")
        key="edges" if method=="edges" else "schur"
        shape=combine(self.records,method)
        item=self.records[-1]
        p=lift(item,shape,key)
        # Reproject onto the current two silhouettes. The original line
        # samples, not the coordinates of projected vertices, are the data.
        for it in range(5):
            state=self.frame.project(p)
            uv=state["uv"]
            need(np.max(np.linalg.norm(uv-before,axis=2))<4.,"changed_outline")
            need(all(np.array_equal(contour(a),contour(b)) for a,b in zip(uv,before,strict=True)),
                 "changed_visibility")
            z=normal(state,readings)[int(key=="edges")]
            step=np.linalg.solve(z[:3,:3],z[:3,6])
            delta=np.max(np.linalg.norm(state["d"][...,:3]@step,axis=2))
            need(np.isfinite(delta),"nonfinite")
            if delta<.005:break
            need(it<4,"nonconvergent")
            p[:3]+=step/max(1.,delta)
        cam=self.frame.camera
        model=m.geometry(state["dims"][[1,2,0]],state["points"],cam,state["center"],data[0].shape[::-1])
        proof=table_native.witness(model,data,cam)
        angle=np.degrees(np.ptp([v["p"][2] for v in self.records])/self.frame.arm)
        return dict(box=model,depth_proof=proof,method=method,frame=stamp,source_frame=self.seed,
            since=self.records[0]["frame"],samples=len(self.records),yaw_span_deg=float(angle),
            accuracy_verified=False,pooled=True,independent=False)
