"""A checked acquisition shared by the two explicit, stationary shot protocols.

The solver sees the receiver's exact list. Protect both the interval used
in the solve and its return to the user. Keep the final frame reference
only while the request runs. Live mode never goes through this path.
"""
from . import fixed_session, pair_session, burst
from .panels import need
from .measure import identity


class Capture:
    def __init__(self,pipe):
        self.pipe=pipe
        self.geom=pipe.geom
        self.rx=self
        self.endpoint=None

    @property
    def closed(self):return self.pipe.rx.closed

    @property
    def hz(self):return self.pipe.hz

    def read(self,now):
        source=self.pipe.rx.read(now)
        gen,frames,_,_=source
        if not self.closed and len(frames)>=8 and now-frames[-1]["seconds"]<.2:
            _,self.peak=burst.guard(frames[-8:],self.geom)
            self.endpoint=frames[-1]
            self.begin=frames[-8]
            self.generation=gen
        return source

    def latest(self):
        result=self.pipe.latest()
        gen,now,_,_=result
        end=self.endpoint
        need(end and now and gen==self.generation and end["generation"]==now["generation"],"moved_surface")
        self.geom.identity(now)
        peak=max(burst.change(end[eye],now[eye]) for eye in ("left","right"))
        need(peak<=1.,"moved_surface")
        self.peak=max(self.peak,peak)
        return result

    def release(self):
        self.begin=self.endpoint=None

    def receipt(self):
        return dict(first=identity(self.begin),last=identity(self.endpoint),frames=8,
                    local_change_fraction=float(self.peak))


class Guarded:
    def __init__(self,owner):
        super().__init__(Capture(owner))

    def capture(self,mode,token):
        # The session's take() already holds its private lock.
        try:
            result,raw=super().capture(mode,token)
            if result.get("ok") and self.owner.endpoint is not None:
                result["capture"]=self.owner.receipt()
            return result,raw
        finally:
            self.owner.release()


class Bench(Guarded,fixed_session.Bench):
    pass


class Adjacent(Guarded,pair_session.Session):
    pass
