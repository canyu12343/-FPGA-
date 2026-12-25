"""Explicit, temporary empty-bench mode for independent automatic measurements.

Changing modes cancels in-flight results. Decoding, point reads, camera data
and alarms continue uninterrupted. No model is carried into another fit.
"""
import threading,time
import numpy as np
import cv2
from udp_contest_v9 import reliable
from . import measure as m,burst,table_native,follow
from .panels import need

TTL=180.
MODEL="outline"


def vacancy(desk,frame):
    """Veto a visible depth island inside the observed support, not a blank certificate."""
    q,c=frame["disp_q"],frame["conf"]
    n,b,_,(fx,fy,cx,cy,B,dc)=desk.table
    y,x=np.ogrid[:q.shape[0],:q.shape[1]]
    d=-fx*B/b*(n[0]*(x-cx)/fx+n[1]*(y-cy)/fy+n[2])
    measured=reliable(q,c)
    diff=q/64.-dc-d
    supported=measured&(d>fx*B/9000.)&(abs(diff)<max(.13,4.*desk.noise))
    inside=np.zeros(q.shape,"u1")
    coords=np.column_stack(np.nonzero(supported)[::-1]).astype("i")
    need(len(coords)>=512,"sparse_desk")
    cv2.fillConvexPoly(inside,cv2.convexHull(coords),1)
    region=cv2.erode(inside,np.ones((25,25),"u1"),borderValue=0)
    raised=measured&(region==1)&(diff>max(.19,5.5*desk.noise))
    grid=cv2.boxFilter(raised.astype("u1"),cv2.CV_16U,(15,15),normalize=False)
    return int(grid.max())


def obstruction(desk,frame):
    # A desk terminates at a wall. Positive residuals above its infinite
    # extrapolation do not mean a package is present. Require independent
    # binocular support for an object in the recorded field.
    from . import desk_position
    peak=vacancy(desk,frame)
    if peak<64:return peak,False
    result=desk_position.position(m.planes(frame),desk.cam,"full")
    return peak,bool(result["surface"].get("found"))


def setup(geom,frames):
    from . import bench_plane,radiometry
    need(table_native.LIB is not None and radiometry.attach(),"missing_radiometry")
    desk=bench_plane.Setup.capture(geom,frames)
    need(not obstruction(desk,frames[-1])[1],"desk_occupied")
    return desk


def confirmed(evidence):
    """Recheck the reason a solid won over an otherwise plausible flat print."""
    from . import solid_wall
    if not isinstance(evidence,dict):return False
    try:
        kind=evidence["kind"]
        if kind=="point":
            return (evidence["separated"]>=max(24,.25*evidence["points"]) and
                    evidence["wins"]>.5*evidence["separated"] and evidence["cells"]>=4 and
                    min(evidence["rows"],evidence["cols"])>=2)
        if kind=="wall":return solid_wall.accept(evidence)
        if kind=="patches":return solid_wall.spread(evidence)
    except (TypeError,KeyError,ValueError):return False
    return False


def isolated(desk,geom,f):
    from . import bench_solid,solid_wall
    result=bench_solid.read(desk,geom,f,MODEL)
    need(result["frame"]==m.identity(f) and result["empty"]==desk.origin and
         not result["inherited_dimensions"] and result["depth_proof"]["cells"]>=4 and
         not result["accuracy_verified"] and result["stats"]["converged"],"desk_witness")
    evidence=solid_wall.certify(result["box"],m.planes(f),desk.table,desk.noise)
    need(confirmed(evidence),"flat_or_unverified")
    return dict(box=result["box"],depth_proof=result["depth_proof"],reason="desk_measured",solid=evidence,
             single_frame=False,blur=result["stats"]["blur"],fit=MODEL)


class Monitor:
    """One operator-controlled mode, logically independent of manual paired shots."""
    def __init__(self,pipe,clock=time.perf_counter,*,verified=False):
        self.verified=verified
        self.reader=None
        self.pipe=pipe
        self.clock=clock
        self.lock=threading.Lock()
        self.version=0
        self.generation=None
        self.origin=None
        self.until=0.
        self.desk=None
        self.phase="off"
        self.reason=""

    def _withdraw(self,cause):
        self.reader=None
        self.version+=1
        self.desk=None
        self.until=0.
        self.reason=cause
        self.phase="blocked" if cause else "off"
        if not cause:self.origin=None

    def _expire(self):
        if self.phase=="on":
            if self.clock()>=self.until:self._withdraw("desk_expired")
            elif self.pipe.rx.closed:self._withdraw("discontinuity")

    def state(self):
        with self.lock:
            self._expire()
            return dict(phase=self.phase,revision=self.version,reason=self.reason,empty=self.origin,
                        seconds=int(max(0.,self.until-self.clock())))

    def engaged(self):
        with self.lock:return self.phase!="off"

    def end(self):
        with self.lock:self._withdraw("")
        return dict(ok=True,desk=self.state())

    def begin(self):
        # The HTTP server serializes requests. The lock additionally protects
        # against stale results from worker threads, shutdown and timeout.
        with self.lock:
            if self.phase!="off":return dict(ok=False,why="desk_active")
            self.version+=1
            key=self.version
            self.phase="preparing"
        try:
            p=self.pipe
            need(p.compiled and "rigid" in p.n,"desk_unavailable")
            need(not p.follow.active(),"following")
            t=self.clock()
            g,items,_,_=p.rx.read(t)
            need(not p.rx.closed and len(items)>=8 and -.003<=t-items[-1]["seconds"]<.2,"missing_frames")
            frames=items[-8:]
            f=frames[-1]
            desk=setup(p.geom,frames)
            reader=None
            if self.verified:
                from .verified_bench import Session
                reader=Session(desk,p.geom)
            new,cur,_,_=p.latest()
            need(new==g and cur is not None and cur["generation"]==f["generation"] and
                 not p.rx.closed and not p.stop.is_set(),"discontinuity")
            p.geom.identity(cur)
            need(follow.profile(desk.origin,m.identity(cur)) and
                 0<=self.clock()-f["seconds"]<5. and -.003<=self.clock()-cur["seconds"]<.25,
                 "expired")
            need(max(burst.change(f[k],cur[k]) for k in ("left","right"))<=1.,"moved_surface")
            desk.validated(cur["disp_q"],cur["conf"])
            need(not obstruction(desk,cur)[1],"desk_occupied")
            with self.lock:
                need(self.phase=="preparing" and self.version==key,"desk_changed")
                self.generation=g
                self.desk=desk
                self.reader=reader
                self.origin=dict(desk.origin)
                self.phase="on"
                self.version+=1
                self.until=f["seconds"]+TTL
            return dict(ok=True,desk=self.state())
        except Exception as e:
            with self.lock:
                if self.version==key:self._withdraw("")
            if isinstance(e,m.NUMERIC):return dict(ok=False,why=str(e)[:72])
            raise

    def review(self,gen,f):
        start=self.clock()
        key=m.identity(f)
        with self.lock:
            self._expire()
            if self.phase=="off":return None
            if self.phase=="on" and (self.generation!=gen or not follow.profile(key,self.origin)):
                self._withdraw("profile_change")
            revision=self.version
            desk=self.desk
            reader=self.reader
            origin=self.origin
            issue=self.reason or "desk_preparing"
        result=dict(box=None,reason=issue)
        if desk is not None and key!=origin:
            try:
                if self.verified:
                    from . import bench_record
                    need(reader is not None,"missing_session")
                    result=bench_record.measure(reader,f)
                else:result=isolated(desk,self.pipe.geom,f)
            except m.NUMERIC as exc:
                why=str(exc)[:80]
                result=dict(box=None,reason=why)
                if why in ("profile_change","reference_expired","invalid raw frame","detached plane"):
                    with self.lock:
                        if self.version==revision:self._withdraw(why)
        return dict(result,method="rigid",frame=key,desk_revision=revision,empty=origin,
              inherited_dimensions=False,accuracy_verified=False,ms=(self.clock()-start)*1000.)

    def accepts(self,result):
        with self.lock:
            self._expire()
            if "desk_revision" not in result:
                return self.phase=="off" and result.get("free_revision",self.version)==self.version
            return (self.phase=="on" and self.version==result["desk_revision"] and
                self.origin==result["empty"] and follow.profile(self.origin,result["frame"]))


def unchanged(base,current,analysis):
    """A retained dimension belongs to the past exposure. Confirm local stability."""
    if base is current or not analysis.get("box"):return True
    if not follow.profile(m.identity(base),m.identity(current)):return False
    if not current["certificate"]["loc_ok"] or current["certificate"]["loc_error"]:return False
    if max(burst.change(base[k],current[k]) for k in ("left","right"))>1.:return False
    return True
