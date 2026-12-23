"""One local-only, identified stereo exposure set for interactive measurements.

An operator submits exactly four integer pixel addresses. The browser
cannot choose intrinsics, depth, dimensions, disk path or pose parameters.
The state includes no reference dimensions or scoring information.
"""
from dataclasses import dataclass
import re
import secrets
import threading
import time
import zlib
import numpy as np
from .. import measure,dashboard
from ..panels import need
from ..joint import lines
from . import guide_corner,guide_face,guide_rays,inspection,gauge,tracking

LIFETIME=180.
PIXELS=re.compile(r"(?:[0-9]{1,3},){7}[0-9]{1,3}")
TOKEN=re.compile(r"[a-f0-9]{32}")


def selection(value):
    need(isinstance(value,str) and PIXELS.fullmatch(value),"guide_pixels")
    a=np.asarray([int(k) for k in value.split(",")]).reshape(4,2)
    need((a<=[639,479]).all(),"guide_pixels")
    return a


def rectangle(corners):
    points=np.asarray(corners,float)
    ctr=points.mean(0)
    u,v=(points-ctr).T
    order=np.argsort(np.arctan2(v,u))
    zone=np.roll(points[order],-np.argmin((points[order]-ctr).sum(1)),axis=0)
    return guide_face.clicks(np.rint(zone)).astype(int).tolist()


def visible_rectangle(v,cam):
    uv=lines.projection(v,cam)[0]
    spans=lines.facing(v,cam)
    choices=[]
    for i,k in enumerate(lines.BITS):
        if not spans[:,i].any():continue
        index=k if spans[1,i] else 0
        a,b=lines.BITS[lines.BITS!=k]
        face=uv[index+np.array([0,a,a+b,b])]
        x,y=face.T
        area=abs(x@np.roll(y,1)-y@np.roll(x,1))
        choices.append((area,face))
    need(choices,"no_visible_face")
    return rectangle(max(choices,key=lambda x:x[0])[1])


@dataclass
class Reading:
    token:str
    frames:tuple
    cam:dict
    snapshot:dict
    source:object
    marks:object
    seed:object
    expires:float


class Session:
    def __init__(self,stream,history):
        self.live=stream
        self.history=history
        self.active=None
        self.lock=threading.Lock()

    def expire(self):
        if not self.lock.acquire(blocking=False):return
        try:
            if self.active is not None and time.perf_counter()>=self.active.expires:
                self.active=None
        finally:
            self.lock.release()

    def head(self):
        pipe=self.live
        need(pipe is not None,"guide_offline")
        now=time.perf_counter()
        _,ring,_,_=pipe.rx.read(now)
        need(not pipe.rx.closed and not pipe.fault and ring and
             -.002<now-ring[-1]["seconds"]<.45,"missing_frames")
        from . import cadence
        model=cadence.stamp(ring[-1],pipe.geom)
        model["arrival"]=ring[-1]["seconds"]
        return model,ring

    def capture(self,seconds=8.,*,stationary=False):
        # Do not concatenate gapped frames or read images from disk. Under
        # network pressure poll the verified receiver for a *single* intact
        # sequence. Every failed attempt leaves no frames in this session.
        need(self.live is not None,"guide_offline")
        expires=time.perf_counter()+seconds
        before=previous=None
        rejected=0
        while True:
            try:
                current,ring=self.head()
            except ValueError as fault:
                if (str(fault)!="missing_frames" or self.live.rx.closed or
                        self.live.fault or time.perf_counter()>=expires):raise
            else:
                if before is not None:
                    need(all(before[name]==current[name] for name in ("epoch","cal","generation"))
                         and gauge.clock_matches(before,current),"guide_expired")
                if before is None:before=previous=current
                if len(ring)==8:
                    if not stationary:return current,ring
                    # All eight exposures must be later than the click (or
                    # than the last rejected exposure). Never trim one bad
                    # frame or search overlapping windows for a lower score.
                    step=(int(current["id"])-int(previous["id"]))&0xffffffff
                    need(step<1<<31 and gauge.clock_matches(previous,current),"guide_expired")
                    if step>=8:
                        try:
                            from . import cadence
                            frames,_=cadence.frames8(ring,self.live.geom)
                        except ValueError as exc:
                            if str(exc)!="moved_surface":raise
                            previous=current
                            rejected+=1
                        else:
                            need(time.perf_counter()<=expires,"missing_frames")
                            return current,ring,frames,rejected
            if time.perf_counter()>=expires:
                raise ValueError("moved_surface" if rejected else "missing_frames")
            time.sleep(.012)

    def start(self,name):
        # A failed replacement must not leave an earlier token usable.
        self.active=None
        f=seed=None
        if name=="camera":
            f,ring,frames,rejected=self.capture(stationary=True)
            info=dict(origin="inspection",first=int(ring[0]["frame_id"]),last=int(f["id"]),
                      epoch=int(f["epoch"]),motion_skips=rejected)
            cam=measure.camera(self.live.geom)
            seed=measure.describe(ring[-1])["hw"]
        else:
            need(self.history is not None and hasattr(self.history,"selected") and
                 re.fullmatch(r"(?:[0-9]|1[0-9]|2[0-6])",name),"guide_archive")
            index=int(name)
            frames,cam=self.history.selected(index)
            info=dict(origin="development",index=index,epoch=97)
        need(len(frames)==8 and all(not frame.flags.writeable for frame in frames),"guide_inputs")
        payload=frames[-1].tobytes()
        token=secrets.token_hex(16)
        # Frozen eighth frame. Never set live flags or mix XYZ payloads.
        snap=dict(info,live=False,frames=8,phase="frozen",token=token,sensor_crc=zlib.crc32(payload),
                  cam=cam,accuracy_verified=False,lifetime=int(LIFETIME))
        dashboard.encode(snap)
        self.active=Reading(token,tuple(frames),cam,snap,f,None,seed,time.perf_counter()+LIFETIME)
        return snap,payload

    def check(self,r):
        if time.perf_counter()>=r.expires:
            self.active=None
            raise ValueError("guide_expired")
        if r.source is not None:
            new,_=self.head()
            if (any(r.source[v]!=new[v] for v in ("epoch","cal","generation")) or
                not gauge.clock_matches(r.source,new)):
                self.active=None
                raise ValueError("guide_expired")

    @staticmethod
    def propose(r,kind):
        if r.marks is None:
            cue={}
            box,_=inspection.reconstruct(r.frames,r.cam)
            if box is not None:
                v=np.asarray(box["corners"])
                try:cue["corner"]=np.rint(guide_rays.suggest(v,r.cam)).astype(int).tolist()
                except measure.NUMERIC:pass
                try:cue["face"]=visible_rectangle(v,r.cam)
                except measure.NUMERIC:pass
            if "face" not in cue and r.seed:
                raw=r.frames[-1]
                planes=tuple(np.ascontiguousarray(raw[k]) for k in ("left","right","disp_q","conf"))
                face,_=tracking.fit(planes,r.cam,r.seed)
                if face:
                    try:cue["face"]=rectangle(face["left"])
                    except measure.NUMERIC:pass
            r.marks=cue
        need(kind in r.marks,"guide_no_hint")
        return dict(marks=r.marks[kind])

    def dispatch(self,action,key="",tap=""):
        need(self.lock.acquire(blocking=False),"busy")
        try:
            if action=="open":return self.start(key)
            r=self.active
            need(r is not None and TOKEN.fullmatch(key) and r.token==key,"guide_expired")
            if action=="release":
                self.active=None
                return dict(phase="released"),None
            self.check(r)
            ts=time.perf_counter()
            if action in ("face","corner"):
                marks=selection(tap)
                solver=guide_corner.measure_corner if action=="corner" else guide_face.measure_face
                answer=solver(r.frames,r.cam,marks)
                if action=="corner":
                    found={(i,j) for i,j,_ in lines.visible(np.asarray(answer["corners"]),r.cam)}
                    edges=[(i,i^bit) for i in range(8) for bit in (1,2,4) if not i&bit]
                    answer["visible"]=[j for j,pair in enumerate(edges) if pair in found]
                data=dict(result=answer,marks=marks.tolist())
            elif action in ("hint-face","hint-corner"):
                data=self.propose(r,action[5:])
            else:raise ValueError("guide_mode")
            self.check(r)
            response=dict(data,token=key,sensor_crc=r.snapshot["sensor_crc"],origin=r.snapshot["origin"],
                live=False,automatic=False,phase="measured" if "result" in data else "suggested",
                action=action,elapsed_ms=(time.perf_counter()-ts)*1000.)
            dashboard.encode(response)
            return response,None
        finally:
            self.lock.release()
