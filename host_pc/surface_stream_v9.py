"""Bounded asynchronous location, independent of manual fitting and the socket."""
from contest_record_v9 import sample_id
from workstation_depth_v9 import STALE
import time

# A display may wait at most one and a half nominal VGA frame periods for its
# own box. On a slow search live video continues without copying an old box.
WAIT=.050


class SurfaceLane:
    """Single task in flight. The receiver owns the only queue of pending frames."""
    def __init__(self,pool,live):
        self.pool=pool
        self.live=live
        self.gen=None
        self.token=0
        self.inflight=None
        self.launched=None
        self.presented=()
        self.overlay=None
        self.submitted=0
        self.retired=0
        self.discarded=0

    def invalidate(self,gen):
        self.gen=gen
        self.token+=1
        self.presented=()
        self.overlay=None
        self.launched=None

    def complete(self,current,closing=False):
        if self.inflight is None:return None
        job,token,key,frames=self.inflight
        if not closing and not job.done():return None
        self.inflight=None
        observation=job.result()
        if token!=self.token or not current or key[0]!=self.gen:
            self.discarded+=1
            return None
        f=frames[-1]
        if key[1]!=sample_id(f):raise ValueError("changed_location_frame")
        self.retired+=1
        return frames,self.live.publish(key,f,observation)

    def poll(self,gen,frames,*,closing=False):
        if not self.live.lock:return frames,None
        if self.gen!=gen or not frames:self.invalidate(gen)
        result=self.complete(bool(frames),closing)
        if not frames:return (),None
        f=frames[-1]
        # Local receiver epochs also advance on a timeout. The wire generation
        # need not equal the epoch, and is checked independently in sample_id.
        if any(t["generation"]!=f["generation"] for t in frames):raise ValueError("mixed_surface_generation")
        if not self.inflight and not closing:
            key=self.live.key_for(gen,f)
            if key!=self.launched:
                job=self.pool.submit(self.live.compute,f)
                self.inflight=job,self.token,key,tuple(frames)
                self.launched=key
                self.submitted+=1
        now=time.perf_counter()
        if result:
            history,det=result
            source=history[-1]
            # Monotonic presentation. Never draw the previous source over a newer frame.
            if (0<=now-source["seconds"]<STALE and
                    (not self.presented or source["seconds"]>=self.presented[-1]["seconds"])):
                self.presented,self.overlay=history,det
        if (not self.presented or now-self.presented[-1]["seconds"]>=WAIT+1./30. or
                (self.presented[-1]["seconds"]<f["seconds"] and now-f["seconds"]>=WAIT) or
                (self.inflight and now-self.inflight[3][-1]["seconds"]>=WAIT)):
            if not self.presented or sample_id(self.presented[-1])!=sample_id(f):
                self.presented=tuple(frames)
                self.overlay=None
        if self.overlay and self.overlay["frame_key"]!=sample_id(self.presented[-1]):
            raise ValueError("misattached_surface")
        return self.presented,self.overlay

