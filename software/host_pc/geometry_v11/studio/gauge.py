"""Numerical field calibration, isolated from every source of measurement truth.

The client can request one of two measured square pitches or a session
operation. It cannot supply photos, corners, rig constants or calibration.
The only input is the already-bound receiver's eight committed frames.
"""
from dataclasses import dataclass
import threading
import time
from udp_contest_v9 import CLOCK
from .. import measure
from ..panels import need
from ..quality import target_grid as grid
from .cadence import frames8, interval, rate_pair, stamp

ACTIONS=frozenset(("read","probe","add","fit","validate","reset"))
LIFETIME=20*60.


@dataclass(frozen=True)
class Set:
    binding: tuple
    expires: float
    pitch: int
    views: tuple
    recent: dict
    candidate: object=None
    fit: object=None
    tests: tuple=()
    checks: tuple=()


def clock_matches(old,new):
    """Do not discard independent completed poses for a transient UDP loss.
    A camera reset, reversed frame sequence or incompatible clock is different.
    Within an observation the receiver still requires all eight adjacent frames.
    """
    a=(int(new["id"])-int(old["id"]))&0xffffffff
    b=(int(new["tick"])-int(old["tick"]))&0xffffffffffffffff
    rate=rate_pair(old,new)
    if not rate:return False
    if a==0:return b==0 and new["crc"]==old["crc"]
    if not interval(b,a,rate):return False
    dt=new["arrival"]-old["arrival"]
    return 0.<=dt and abs(dt-b/CLOCK)<.45+.001*dt


def follow(old,new):
    a=(int(new["id"])-int(old["id"]))&0xffffffff
    b=(int(new["tick"])-int(old["tick"]))&0xffffffffffffffff
    need(a>=8 and interval(b,a,rate_pair(old,new)) and
         new["crc"]!=old["crc"],"grid_same_burst")


def update(state,action,obs,cam,binding,now,ident):
    pitch=obs.report["pitch_mm"] if obs else None
    if action=="probe":return state,None
    if state:
        need(state.expires>now and binding==state.binding,"grid_expired")
        if action!="fit":
            need(pitch==state.pitch,"grid_different_pitch")
            follow(state.recent,ident)
    if action=="add":
        need(not state or state.candidate is None,"grid_locked")
        need(max(abs(x) for x in obs.report["span_error_pct"])<12.,"grid_check_pitch")
        old=state.views if state else ()
        need(len(old)<grid.MAX_POSES,"grid_full")
        grid.fresh(obs,old)
        return Set(binding,now+LIFETIME,pitch,(*old,obs),ident),None
    need(state,"grid_empty")
    if action=="fit":
        need(state.candidate is None,"grid_locked")
        pair,fit=grid.calibrate(state.views,cam,state.pitch)
        return Set(binding,now+LIFETIME,state.pitch,state.views,state.recent,pair,fit),None
    need(action=="validate" and state.candidate is not None,"grid_fit_first")
    need(len(state.tests)<grid.MAX_POSES,"grid_full")
    grid.fresh(obs,state.views+state.tests)
    check=grid.compare(state.candidate,obs,pitch,cam)
    return Set(binding,now+LIFETIME,pitch,state.views,ident,
               state.candidate,state.fit,(*state.tests,obs),(*state.checks,check)),check


def overview(state):
    samples=state.views if state else ()
    checks=state.checks if state else ()
    comparison=None
    if checks:
        from statistics import median
        comparison={key:median(r[key] for r in checks) for key in
                    ("row_p95_px","installed_row_p95_px","span_max_pct","installed_span_max_pct")}
    return dict(coverage=grid.coverage(samples),minimum=grid.MIN_POSES,maximum=grid.MAX_POSES,
                comparison=comparison,
                pitch=state.pitch if state else None,candidate=state.fit if state else None,
                tests=len(state.tests) if state else 0,applied=False,images_saved=False)


class Survey:
    def __init__(self,stream):
        self.stream=stream
        self.state=None
        self.lock=threading.Lock()

    def expire(self):
        if not self.lock.acquire(blocking=False):return
        try:
            if self.state and time.perf_counter()>=self.state.expires:self.state=None
        finally:
            self.lock.release()

    def source(self):
        stream=self.stream
        now=time.perf_counter()
        _,ring,_,_=stream.rx.read(now)
        need(not stream.rx.closed and not stream.fault and len(ring)==8 and
             -.002<=now-ring[-1]["seconds"]<.2,"missing_frames")
        frame=stamp(ring[-1],self.stream.geom)
        frame["arrival"]=ring[-1]["seconds"]
        binding=(frame["epoch"],frame["cal"])
        if self.state and (now>=self.state.expires or binding!=self.state.binding or
                           not clock_matches(self.state.recent,frame)):
            self.state=None
            raise ValueError("grid_expired")
        return binding,ring,frame

    def invoke(self,action,pitch=None):
        need(action in ACTIONS,"invalid_command")
        need(self.lock.acquire(blocking=False),"busy")
        try:
            if action=="reset":
                self.state=None
                return dict(phase="ready",**overview(None))
            binding,ring,frame=self.source()
            if action=="read":
                return dict(phase="ready",**overview(self.state))
            cam=measure.camera(self.stream.geom)
            need(cam["baseline_mm"]>0.,"grid_camera")
            then=time.perf_counter()
            obs=None
            if action!="fit":
                grid.board(pitch)
                raw,motion=frames8(ring,self.stream.geom)
                obs=grid.observe(raw,cam,pitch)
            initial=self.state
            proposed,test=update(initial,action,obs,cam,binding,then,frame)
            after,_,latest=self.source()
            need(after==binding and self.state is initial and clock_matches(frame,latest),
                 "grid_expired")
            result=dict(phase="ready",**overview(proposed),test=test,
                        elapsed_ms=(time.perf_counter()-then)*1000.)
            if obs:
                result.update(observation=obs.report,first=int(ring[0]["frame_id"]),
                              last=int(frame["id"]),motion=float(motion))
            from ..dashboard import encode
            encode(result)
            self.state=proposed
            return result
        finally:
            self.lock.release()
