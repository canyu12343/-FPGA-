"""Operator-initiated table motion after a verified, locked acquisition.

Pose mode inherits the reference spans. A separate, explicit operation
solves them again on each exposure. Every accepted position requires
both eyes on this exposure, fresh hardware Q6 and a consecutive wire ID.
No user data can specify dimensions, pose, image buffers or a seed frame.
"""
from collections import deque,Counter
import secrets,threading,time,zlib
import numpy as np
from . import measure as m, fixed_session as fs, edge_motion as em
from .panels import need
from . import table_native
from udp_contest_v9 import CLOCK


def profile(a,b):
    return all(a[k]==b[k] for k in ("generation","epoch","cal"))


def identity_key(seq):
    return "%08x-%016x-%08x"%(seq["id"],int(seq["tick"]),seq["crc"])


def link(prev,cur):
    dt=(int(cur["tick"])-int(prev["tick"]))&0xffffffffffffffff
    need(profile(prev,cur),"profile_change")
    need((cur["id"]-prev["id"])&0xffffffff==1 and CLOCK*.025<dt<CLOCK*.045,"discontinuity")


def prepare(meta,raw,geom):
    """Use the original seven-byte OSC9 raster, even for a multi-view box."""
    s=meta["shots"]["rigid"]
    frame=meta["frame"]
    need(meta["source"]=="rigid" and s["frame"]==frame and meta["key"]==s["key"]==identity_key(frame)
         and not s.get("inherited_dimensions") and not meta["dim"],"invalid_source")
    need(geom.wire.epoch==frame["epoch"] and geom.wire.calib_id==frame["cal"] and
         not meta["loc_error"] and meta["loc_ok"],"profile_change")
    need(len(raw)==640*480*7 and zlib.crc32(raw)==frame["crc"],"crc")
    mat=np.frombuffer(raw,np.uint8).reshape(480,640,7)
    data=tuple(np.ascontiguousarray(a) for a in
          (mat[:,:,2],mat[:,:,3],mat[:,:,4].astype("u2")+256*mat[:,:,5].astype("u2"),mat[:,:,6]))
    b=s["box"]
    cam=m.camera(geom)
    need(cam==meta["cam"] and not b.get("accuracy_verified"),"invalid_source")
    check=m.geometry(b["dims"],b["corners"],cam,b["xyz"])
    fs.depth_proof(check,data,cam)
    return dict(token=secrets.token_hex(16),at=time.perf_counter(),seed=dict(frame),
          origin="bench" if s.get("views") else "two_faces" if s.get("observations") else "rigid",
          anchor=em.Anchor(check,cam,data),dims=check["dims"])


def step(geom,session,frame,prev=None,p=None):
    start=time.perf_counter()
    geom.identity(frame)
    ident=m.identity(frame)
    seed=session["seed"]
    need(profile(seed,ident),"profile_change")
    if prev is not None:link(prev,ident)
    else:
        dt=(int(ident["tick"])-int(seed["tick"]))&0xffffffffffffffff
        gap=(ident["id"]-seed["id"])&0xffffffff
        need((gap==0 and seed==ident) or (0<gap<=1500 and CLOCK*.025<dt/gap<CLOCK*.045),
             "old_reference")
    need(not m.describe(frame)["dim"] and frame["certificate"]["loc_ok"] and
         not frame["certificate"]["loc_error"],"bad_input")
    data=m.planes(frame)
    a=session["anchor"].locate(data,p,mode="pose")
    need(a["inherited_dimensions"] and np.allclose(session["dims"],a["box"]["dims"],atol=.001,rtol=0.),
         "changed_shape")
    if prev is None:
        # Guard against an item being exchanged while the operator reviewed
        # the still. Require a static start before allowing motion.
        old=session["anchor"]
        uv=old.frame.project(np.asarray(a["p"]))["uv"]
        need(np.max(np.linalg.norm(uv-old.home,axis=2))<2.,"moved_before_start")
    if "work" in session:
        # Use only the rigid displacement to start this fit. The optimizer
        # measures all three dimensions from the current stereo exposure.
        fresh=session["work"].measure(data,a["p"])
        need(fresh["inherited_dimensions"] is False and fresh["depth_proof"]["cells"]>=4,
             "invalid_measurement")
        a=dict(box=fresh["box"],label="remeasured",p=a["p"],inherited_dimensions=False,
               empty=session["empty"],depth_proof=fresh["depth_proof"],stats=fresh["stats"],
               contour_steps=fresh["steps"],verified_lines=a["verified_lines"],accuracy_verified=False)
    end=time.perf_counter()
    return dict(a,method="track",source_frame=seed,source_method=session["origin"],frame=ident,
                ms=(end-start)*1000.,host_ms=(end-frame["seconds"])*1000.,key=identity_key(ident))


class Follow:
    def __init__(self,owner):
        self.pipe=owner
        self.cv=threading.Condition()
        self.offered=None
        self.job=None
        self.history=deque(maxlen=4)
        self.reason=""
        self.counts=Counter()

    def clear(self,reason=""):
        self.offered=None
        self.job=None
        self.reason=reason
        self.history.clear()
        if reason:self.counts["stop_"+reason]+=1
        self.cv.notify_all()

    def offer(self,meta,raw):
        model=meta.get("shots",{}).get("rigid") or {}
        if meta.get("source")!="rigid" or raw is None or not model.get("box"):return
        try:pending=prepare(meta,raw,self.pipe.geom)
        except m.NUMERIC as e:
            meta["cannot_follow"]=str(e)[:60]
            return
        with self.cv:
            if self.job is None:
                self.offered=pending
                self.reason=""
                meta["track_offer"]=pending["token"]
                # Refit requires the live empty-table capture and the
                # exact converged first pose it produced, never a cold box.
                if (table_native.LIB is not None and pending["origin"]=="bench" and
                       model.get("standalone") and model.get("views")==[pending["seed"]]
                       and model.get("empty")):
                    pending["empty"]=dict(model["empty"])
                    meta["can_remeasure"]=True

    def rebind(self,job,now):
        from .current_shape import LiveFit
        desk=getattr(self.pipe,"bench",None)
        need(desk and "empty" in job and desk.lock.acquire(blocking=False),"missing_desk")
        try:
            need(desk.initial and now<desk.expires and desk.empty_id==job["empty"] and
                 desk.pose_id==job["seed"] and desk.initial[0]["standalone"],"expired")
            q=desk.initial[0]
            need(q["frame"]==job["seed"] and q["empty"]==job["empty"] and
                 np.array_equal(q["box"]["dims"],job["dims"]),"changed_source")
            fit=LiveFit.from_capture(desk.initial,m.camera(self.pipe.geom))
            need(time.perf_counter()<desk.expires,"expired")
            job.update(work=fit,valid_until=desk.expires)
        finally:desk.lock.release()

    def command(self,action,token):
        with self.cv:
            if action=="unfollow":
                self.clear()
                return dict(ok=True)
            now=time.perf_counter()
            p=self.offered
            if action not in ("follow","remeasure") or not p or not secrets.compare_digest(p["token"].encode(),token.encode()):
                return dict(ok=False,why="invalid_source")
            if now-p["at"]>30.:
                self.offered=None
                return dict(ok=False,why="expired")
            if action=="remeasure":
                try:self.rebind(p,now)
                except m.NUMERIC as exc:return dict(ok=False,why=str(exc)[:70])
            self.job=p
            p.update(start=now,previous=None,p=None)
            self.offered=None
            self.history.clear()
            self.reason=""
            self.counts["requested"]+=1
            self.cv.notify_all()
            return dict(ok=True,seed=p["seed"]["id"],mode="measure" if "work" in p else "pose")

    def active(self):
        with self.cv:return self.job is not None

    def trial_anchor(self,seconds):
        with self.cv:
            job=self.job
            if (job is None or "work" not in job or job["previous"] is None
                    or time.perf_counter()+seconds>=job["valid_until"]):return None
            return dict(seed=dict(job["seed"]),empty=dict(job["empty"]))

    def snapshot(self,frame,wait=0.):
        with self.cv:
            if self.job is None:
                return (dict(phase="lost",reason=self.reason) if self.reason else None),None
            job=self.job
            ident=m.identity(frame)
            if not profile(ident,job["seed"]):
                self.clear("profile_change")
                return dict(phase="lost",reason=self.reason),None
            self.cv.wait_for(lambda:job is not self.job or any(r["frame"]==ident for r in self.history),
                             timeout=wait)
            if self.job is not job:
                return (dict(phase="lost",reason=self.reason) if self.reason else None),None
            current=next((r for r in self.history if r["frame"]==ident),None)
            state=dict(phase="live" if current else "pending",seed=job["seed"]["id"],
                       mode="measure" if "work" in job else "pose")
            return state,current

    def tick(self,job):
        now=time.perf_counter()
        gen,frames,_,_=self.pipe.rx.read(now)
        need(not self.pipe.rx.closed and frames and -.003<=now-frames[-1]["seconds"]<.16,"stream_lost")
        need(now-job["start"]<180. and now<job.get("valid_until",float("inf")),"expired")
        prev=job["previous"]
        if prev is not None:
            last=m.identity(frames[-1])
            if last==prev:return False
            need(profile(prev,last),"profile_change")
            seq=(prev["id"]+1)&0xffffffff
            frame=next((f for f in frames if f["frame_id"]==seq),None)
            need(frame is not None,"discontinuity")
        else:frame=frames[-1]
        need(-.003<=now-frame["seconds"]<.16,"backlog")
        trial=getattr(self.pipe,"trial",None) if "work" in job else None
        if trial:trial.started_solve("refit",gen,frame)
        estimate=step(self.pipe.geom,job,frame,prev,job["p"])
        need(time.perf_counter()-frame["seconds"]<.16,"backlog")
        need(time.perf_counter()<job.get("valid_until",float("inf")),"expired")
        from .dashboard import encode
        encode(estimate)
        with self.cv:
            live=(job is self.job)
            if live:
                job.update(previous=estimate["frame"],p=estimate["p"])
                self.history.append(estimate)
                self.counts["positions"]+=1
                if "work" in job:self.counts["remeasured"]+=1
                self.cv.notify_all()
        if trial:trial.solved("refit",live,dict(estimate,method="refit"))
        return True

    def run(self):
        while not self.pipe.stop.is_set():
            with self.cv:
                if self.offered and time.perf_counter()-self.offered["at"]>30.:self.offered=None
                if self.job is None:
                    self.cv.wait(.1)
                    continue
                job=self.job
            try:
                if not self.tick(job):self.pipe.stop.wait(.002)
            except Exception as e:
                expected=isinstance(e,m.NUMERIC)
                trial=getattr(self.pipe,"trial",None) if "work" in job else None
                if trial:trial.solved("refit",False,error=str(e)[:72] if expected else type(e).__name__)
                with self.cv:
                    if self.job is job:self.clear(str(e)[:72] if expected else "solver_exception")
                if not expected:
                    import traceback
                    traceback.print_exc()
        with self.cv:self.clear()
