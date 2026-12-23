"""Single-flight, post-click sampling for the live workstation only.

A trigger may wait through receiver gaps. No burst ever spans a gap. Acquisition
can retry motion, never a reconstruction, and does not touch the archive.
"""
import secrets
import threading
import time
from . import inspection as base, cadence
from .gauge import clock_matches
from ..panels import need


def stamp(frame,geom=None):
    return dict(cadence.stamp(frame,geom),arrival=frame["seconds"])


def same_clock(anchor, tail):
    need(all(anchor[k]==tail[k] for k in ("epoch","cal","generation")),"different_profile")
    need(clock_matches(anchor,tail),"discontinuity")


class Trigger(base.Inspection):
    def __init__(self, stream, *, timeout=7.5):
        super().__init__(stream)
        need(0.<timeout<=8.,"invalid_timeout")
        self.timeout=timeout
        self.abort=threading.Event()

    def close(self):
        self.abort.set()
        super().close()

    def _evaluate(self,mode,gen,frames,request):
        if cadence.speed(self.stream.geom)==30:
            return super()._evaluate(mode,gen,frames,request)
        from .high_exposure import evaluate
        return evaluate(self,mode,gen,frames,request)

    def available(self):
        need(not self.abort.is_set() and not self.stream.rx.closed and
             not self.stream.fault and not getattr(self.stream.rx,"failure",None),"camera_offline")

    def start(self, mode, token=None):
        if mode=="clear":
            return super().start(mode,token)
        with self.guard:
            need(not self.closed and mode in self.modes,"invalid_command")
            need(self.state["phase"]!="running","busy")
            if mode=="adjacent":
                first=self.first.active()
                need(first and isinstance(token,str) and token.isascii() and
                     secrets.compare_digest(token,first["token"]),"expired_front")
            self.available()
            click=time.perf_counter()
            gen,ring,_,_=self.stream.rx.read(click)
            anchor=stamp(ring[-1],self.stream.geom) if ring else None
            if mode=="first":
                self.first=base.Timed(None,0.)
            if mode in ("reference","first","adjacent"):
                self.series=None
            if mode=="reference":
                self.reference=base.Timed(None,0.)
            self.report=base.Timed(None,0.)
            request=secrets.token_hex(12)
            self.state=dict(phase="running",mode=mode,request=request,step="acquire",
                            contiguous=0,peak=0,wait_ms=0,motion_restarts=0)
            self.job=threading.Thread(target=self.collect,args=(mode,request,click,gen,anchor),
                                      name="fresh-burst",daemon=True)
            self.job.start()
            return self.status()

    def collect(self,mode,request,click,gen,anchor):
        deadline=click+self.timeout
        floor=click
        peak=restarts=gaps=0
        prior=anchor
        try:
            while True:
                self.available()
                now=time.perf_counter()
                need(now<deadline,"moved_surface" if restarts and peak==8 else "capture_timeout")
                current,ring,_,_=self.stream.rx.read(now)
                # A producer can commit while we are descheduled at the lock.
                now=time.perf_counter()
                self.available()
                if current!=gen:
                    gaps+=1
                    gen=current
                # Never append to this tuple. The receiver alone owns continuity.
                burst=tuple(f for f in ring if f["seconds"]>floor)
                if burst:
                    tail=stamp(burst[-1],self.stream.geom)
                    if prior is not None:
                        same_clock(prior,tail)
                    prior=tail
                    if anchor is not None:
                        same_clock(anchor,tail)
                    else:
                        anchor=tail
                n=len(burst)
                peak=max(peak,n)
                elapsed=round((now-click)*1000)
                with self.guard:
                    self.state.update(contiguous=n,peak=peak,wait_ms=elapsed,
                                      motion_restarts=restarts,receiver_changes=gaps)
                if n!=8 or now-burst[-1]["seconds"]>=.16:
                    self.abort.wait(.009)
                    continue
                times=[x["seconds"] for x in burst]
                need(times[-1]<=now+.002 and times[-1]<deadline and
                     all(a<=b for a,b in zip(times,times[1:])),"discontinuity")
                # Keep frame identities and the final wire bytes together even
                # when the current live view advances during geometry solving.
                with self.guard:
                    self.state.update(step="verify",exposure=burst[-1]["frame_id"])
                begin=time.perf_counter()
                try:
                    result,first,ref=self._evaluate(mode,gen,burst,request)
                except ValueError as exc:
                    if str(exc)!="moved_surface":
                        raise
                    restarts+=1
                    floor=times[-1]
                    with self.guard:
                        self.state.update(step="acquire",motion_restarts=restarts,contiguous=0)
                        self.counts["motion_restarts"]+=1
                    continue
                break
            finish=time.perf_counter()
            result.update(elapsed_ms=(finish-click)*1000.,solve_ms=(finish-begin)*1000.,
                          acquisition=dict(wait_ms=elapsed,receiver_changes=gaps,
                                           motion_restarts=restarts,post_trigger=True))
            base.d.encode(result)
            with self.guard:
                if self.closed or self.abort.is_set():
                    return
                if first:
                    self.first=base.Timed(first,finish+180.)
                if mode=="adjacent":
                    self.first=base.Timed(None,0.)
                if ref:
                    self.reference=base.Timed(ref,finish+600.)
                self.report=base.Timed((result,burst[-1]["raw"]),finish+180.)
                self.state.update(phase="ready",step="complete",outcome=result["outcome"],
                                  elapsed_ms=result["elapsed_ms"])
                self.counts[result["outcome"]]+=1
                if gaps:self.counts["recovered_after_gap"]+=1
        except Exception as exc:
            if not isinstance(exc,base.m.NUMERIC):
                import traceback
                traceback.print_exc()
            code=str(exc)[:80] if isinstance(exc,ValueError) else "inspection_error"
            with self.guard:
                if self.closed or self.abort.is_set():
                    return
                self.counts["rejected"]+=1
                self.counts["failure_"+code]+=1
                self.state.update(phase="rejected",step="failed",reason=code,
                                  elapsed_ms=(time.perf_counter()-click)*1000.)
