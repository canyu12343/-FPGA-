"""Pose prediction and *new* dimensional measurements on an unchanging desk.

Only two earlier poses and the original stereo acquisition are inputs to
the next search. All three span increments start at zero. They have no
prior or temporal filter in the six-dimensional normal equations.
A failed update invalidates the sequence. There is no reacquisition here.
"""
import time
import numpy as np
from . import direct_box,edge_motion,current_shape,in_frame_fit,table_native,measure as m
from . import follow
from .panels import need
from udp_contest_v9 import CLOCK

MODES=("descriptor","velocity","velocity_retry")


def coordinates(frame,box,near):
    """Invert direct_box.Frame.project on the desk, preserving vertex order."""
    v=np.asarray(box["corners"],float)
    expect=np.asarray(near,float)
    H,U,V=v[[1,2,4]]-v[0]
    sizes=np.linalg.norm([H,U,V],axis=1)
    base=frame.base
    theta=np.arctan2(U@base[2],U@base[1])
    yaw=theta+2*np.pi*round((expect[2]/frame.arm-theta)/(2*np.pi))
    foot=v.mean(0)-base[0]*sizes[0]/2.
    p=np.r_[(foot-frame.foot)@base[1:].T,yaw*frame.arm,sizes-frame.dims]
    match=frame.project(p)
    need(np.max(abs(match["points"]-v))<.01,"inconsistent_frame")
    return p


def limit(frame,p):
    uv=frame.project(p)["uv"]
    need(np.isfinite(uv).all(),"invalid_projection")
    return uv


class Track:
    """For controlled comparisons. Use a separate object per reading mode."""
    def __init__(self,geom,first,model,mode,observation=None):
        need(mode in MODES and table_native.LIB is not None,"kernel_or_mode")
        geom.identity(first)
        need(not m.describe(first)["dim"] and first["certificate"]["loc_ok"] and
             not first["certificate"]["loc_error"],"bad_input")
        self.first=self.last=m.identity(first)
        self.mode=mode
        self.geom=geom
        self.cam=m.camera(geom)
        data=m.planes(first)
        self.box=m.geometry(model["dims"],model["corners"],self.cam,model["xyz"],data[0].shape[::-1])
        self.proof=table_native.witness(self.box,data,self.cam)
        self.fixed=None
        if observation is not None:
            value,bundle=observation
            need(value["box"]==model and value.get("standalone") and all(np.array_equal(x,y)
                       for x,y in zip(bundle[0],data,strict=True)),"crossed_reference")
            self.fixed=current_shape.LiveFit.from_capture(observation,self.cam)
        self.frame=direct_box.Frame(model,self.cam) if not self.fixed else self.fixed.frame
        self.anchor=None
        if mode!="velocity":
            self.anchor=edge_motion.Anchor(self.box,self.cam,data)
        self.pose=np.zeros(6)
        self.previous=None
        self.stamp=None
        self.new=True
        self.failed=False

    def update(self,f):
        need(not self.failed,"lost")
        # Any exception, including bad identity or a failed optical proof,
        # consumes the active track. No later frame resumes that track.
        self.failed=True
        t0=time.perf_counter()
        self.geom.identity(f)
        key=m.identity(f)
        follow.link(self.last,key)
        need(not m.describe(f)["dim"] and f["certificate"]["loc_ok"] and
             not f["certificate"]["loc_error"],"bad_input")
        data=m.planes(f)
        dt=(int(key["tick"])-int(self.last["tick"]))&0xffffffffffffffff
        age=(int(key["tick"])-int(self.first["tick"]))&0xffffffffffffffff
        need(0<age<=50*CLOCK,"reference_expired")
        initial=self.pose.copy()
        prev=limit(self.frame,self.pose)
        if self.previous is not None:
            initial[:3]+=(self.pose[:3]-self.previous[:3])*dt/self.stamp
        need(not initial[3:].any(),"pose_only")
        cause=None
        route="velocity"
        if self.mode!="descriptor":
            try:
                need(np.max(np.linalg.norm(limit(self.frame,initial)-prev,axis=2))<=12.,"fast_motion")
                item,x=self.fit(data,initial,prev)
            except m.NUMERIC as exc:
                cause=str(exc)[:70]
                if self.mode!="velocity_retry":raise
        if cause is not None or self.mode=="descriptor":
            route="descriptor"
            optical=self.anchor.locate(data,self.pose,mode="pose")
            initial=np.asarray(optical["p"],float)
            need(not initial[3:].any(),"pose_only")
            item,x=self.fit(data,initial,prev)
        self.previous,self.pose=self.pose,np.r_[x[:3],0.,0.,0.]
        self.stamp=dt
        self.last=key
        self.new=False
        self.failed=False
        return dict(box=item["box"],frame=key,source_frame=self.first,
                    mode=self.mode,route=route,retry_reason=cause,
                    measured="bench" if self.fixed else "stereo",
                    steps=item["steps"],depth_proof=item["depth_proof"],
                    ms=(time.perf_counter()-t0)*1000,
                    accuracy_verified=False,inherited_dimensions=False)

    def fit(self,data,p,prev):
        val=(self.fixed.measure(data,p) if self.fixed else
             in_frame_fit.fit(data,self.frame,p,"table"))
        need(val.get("box") and val.get("inherited_dimensions") is False and
             val["depth_proof"]["cells"]>=4,"incomplete_measurement")
        state=coordinates(self.frame,val["box"],p)
        bounded=limit(self.frame,state)
        need(np.max(np.linalg.norm(bounded-prev,axis=2))<=12.,"fast_motion")
        return val,state
