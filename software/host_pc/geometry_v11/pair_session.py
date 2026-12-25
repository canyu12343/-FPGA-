"""Exclusive RAM-only capture for the adjacent-front protocol."""
import secrets
import threading
import time
from . import measure,turn,capture_scope


class Session:
    def __init__(self,owner):
        self.owner=owner
        self.lock=threading.Lock()
        self.first=None
        self.start_gen=None

    def expire(self):
        if not self.lock.acquire(blocking=False):return
        try:
            if self.first and time.perf_counter()-self.first[1]>=180.:self.first=None
        finally:self.lock.release()
    def take(self,mode,token):
        if not self.lock.acquire(blocking=False):return dict(ok=False,why="busy"),None
        try:
            return self.capture(mode,token)
        except measure.NUMERIC as e:
            return dict(ok=False,why=str(e)[:90]),None
        finally:self.lock.release()

    def capture(self,mode,token):
        from . import dashboard as d
        if mode=="clear":
            if self.first and self.first[0]==token:self.first=None
            return dict(ok=True),None
        t0=time.perf_counter()
        if mode=="front":
            self.first=None
        elif mode=="adjacent":
            if not self.first or not secrets.compare_digest(self.first[0].encode(),token.encode()):
                raise ValueError("unknown_capture")
            if not (1.<t0-self.first[1]<180.):
                if t0-self.first[1]>=180.:self.first=None
                raise ValueError("expired")
        else:raise ValueError("unknown_view")
        p=self.owner
        gen,frames,hz,counts=p.rx.read(t0)
        if p.rx.closed or len(frames)<8 or t0-frames[-1]["seconds"]>.2:
            raise ValueError("missing_frames")
        f=frames[-1]
        if mode=="adjacent":
            capture_scope.validate(self.first[2]["frame"],measure.identity(f),self.start_gen,gen)
        view=turn.take(frames[-8:],p.geom)
        now=time.perf_counter()
        g,cur,_,_=p.latest()
        if (not cur or g!=gen or now-cur["seconds"]>.3 or now-f["seconds"]>7.5 or
            not d.compatible(d.scene(f),d.scene(cur))):raise ValueError("moved_surface")
        if mode=="front":
            token=secrets.token_hex(12)
            self.start_gen=gen
            self.first=(token,now,view)
            return dict(ok=True,token=token,frame=view["frame"]["id"],n=view["samples"]),None
        first=self.first[2]
        result=turn.pair(first,view,measure.camera(p.geom),same_upright_adjacent=True)
        result.update(frame=view["frame"],surface=dict(found=False),host_ms=(now-f["seconds"])*1.e3,
                      ms=(now-t0)*1.e3,key=d.tag(f),age_ms=(now-f["seconds"])*1.e3)
        meta=d.info(p.geom,f,hz,p.hz,counts,now)
        meta.update(ok=True,live=True,available=True,source="rigid",shots=dict(rigid=result),
                    errors={},done={},active={})
        d.encode(meta)
        self.first=None
        return meta,f["raw"]
