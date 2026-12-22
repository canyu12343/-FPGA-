"""Demand driven carton solves. A viewer never drives the frame clock.

One producer per server, one numeric answer, and no additional image queue.
A reader must still find the exact exposure in the verified receiver ring.
"""
import threading,time,traceback
from collections import Counter
from . import measure


class Stream:
    def __init__(self,pipe,fresh):
        self.pipe,self.fresh=pipe,fresh
        self.carton_gate=threading.Lock()
        self.carton_result=None
        self.continuous=bool(getattr(pipe,"stream_cartons",False))
        self.cv=threading.Condition()
        self.closed=False
        self.last=None
        self.until=0.
        self.counts=Counter()
        if self.continuous:
            if not callable(getattr(pipe,"parcel_solver",None)):raise ValueError("missing carton solver")
            self.worker=threading.Thread(target=self.run,name="current-carton",daemon=True)
            self.worker.start()

    def close(self):
        with self.cv:
            self.closed=True
            self.cv.notify_all()
        if self.continuous:self.worker.join(2.)

    def other(self):
        return self.pipe.auto_desk.engaged() or self.pipe.follow.active()

    def active(self):
        trial=self.pipe.trial
        return time.perf_counter()<self.until or (trial and trial.busy and trial.kind=="carton")

    def run(self):
        after=""
        while not self.pipe.stop.is_set():
            try:
                with self.cv:
                    if self.closed:return
                    if not self.active():
                        self.last=None
                        # A trial can start without an open viewer.
                        self.cv.wait(.015)
                        continue
                if self.other():
                    with self.cv:self.last=None
                    self.pipe.stop.wait(.012)
                    continue
                meta,raw=self.solve(after)
                if raw is None:
                    if meta is not None:
                        after=""
                        with self.cv:
                            self.last=None
                            self.cv.notify_all()
                        self.pipe.stop.wait(.01)
                    continue
                if "carton" not in meta["shots"]:
                    del raw
                    self.pipe.stop.wait(.008)
                    continue
                after=meta["key"]
                identifier=id(raw)
                del raw
                with self.cv:
                    v=meta["shots"]["carton"]
                    self.counts["shared" if v["shared"] else "solved"]+=1
                    if v.get("box") and not v["shared"]:self.counts["full"]+=1
                    self.last=[meta,identifier,time.perf_counter(),0]
                    self.cv.notify_all()
            except Exception:
                self.counts["errors"]+=1
                with self.cv:
                    self.last=None
                    self.cv.notify_all()
                traceback.print_exc()
                self.pipe.stop.wait(.1)

    def exact(self,answer,now):
        if answer is None:return
        meta,identity,completed,_=answer
        if not 0.<=now-completed<.06:return
        gen,ring,_,_=self.pipe.rx.read(now)
        if not ring or gen!=meta["rx_generation"] or self.pipe.rx.closed or self.pipe.rx.failure:return
        frame=meta["frame"]
        latest=ring[-1]
        if (latest["generation"]!=frame["generation"] or latest["cfg_epoch"]!=frame["epoch"] or
            latest["calib_id"]!=frame["cal"] or self.pipe.auto_desk.state()["revision"]!=meta["desk"]["revision"]
            or self.other() or self.closed or self.pipe.stop.is_set()):return
        for f in reversed(ring):
            if id(f["raw"])!=identity or measure.identity(f)!=frame:continue
            # Age can only increase, even with a synthetic or replay receiver.
            age=max(meta["age_ms"]+1000.*(now-completed),1000.*(now-f["seconds"]))
            if not 0.<=age<1000.*self.fresh:return
            with self.cv:
                shared=answer[3]>0
                answer[3]+=1
                self.counts["deliveries"]+=1
            v=meta["shots"]["carton"]
            v=dict(v,age_ms=age,shared=shared or v["shared"])
            self.pipe.n_out+=1
            return dict(meta,age_ms=age,shots=dict(carton=v)),f["raw"]

    def read(self,after):
        if not self.continuous:return self.solve(after)
        end=time.perf_counter()+.11
        with self.cv:
            self.until=end+.35
            self.cv.notify_all()
        previous=None
        while True:
            if self.closed or self.pipe.stop.is_set():return None,None
            if self.other():
                return self.pipe.get(after,"live",.08,aligned=False,carton_only=True)
            now=time.perf_counter()
            if now>=end or self.pipe.rx.closed or self.pipe.rx.failure:
                gen,f,_,counts=self.pipe.latest()
                if self.pipe.rx.closed or self.pipe.rx.failure or f is None or now-f["seconds"]>=self.fresh:
                    return dict(live=False,counts=counts,failed=bool(self.pipe.rx.failure)),None
                return None,None
            with self.cv:
                a=self.last
                if a is None or a is previous or a[0]["key"]==after:
                    self.cv.wait(min(.015,end-now))
                    continue
                previous=a
            result=self.exact(a,time.perf_counter())
            if result is not None:return result

    def solve(self,after):
        from . import carton_now
        pipe=self.pipe
        meta,raw=pipe.get(after,"live",.08,aligned=False,carton_only=True,producing=self.continuous)
        if (raw is None or (meta.get("tracking") or {}).get("phase") not in (None,"lost") or
            (meta.get("desk") or {}).get("phase","off")!="off"):
            return meta,raw
        received=time.perf_counter()
        frame=meta["frame"]
        solver=getattr(pipe,"parcel_solver",None)
        # Waiting for a new exposure must not prevent another viewer from
        # reading the current one. Only the numerical solve is serialized.
        signature=(meta["key"],meta["rx_generation"],frame.copy(),meta["cam"].copy(),meta["dim"],meta["loc_ok"],
                   meta["loc_error"],id(raw),solver)
        trial=getattr(pipe,"trial",None)
        slot=None
        if not self.carton_gate.acquire(timeout=.09):return None,None
        try:
            start=time.perf_counter()
            if meta["age_ms"]+1000*(start-received)>=1000*self.fresh:return None,None
            cached=self.carton_result
            shared=bool(cached and cached[0]==signature and 0.<=start-cached[1]<self.fresh)
            if shared:
                _,_,v,elapsed=cached
            else:
                if trial and trial.busy:slot=trial.start_carton(pipe,meta,raw)
                try:v=solver(meta,raw) if solver else carton_now.analyze(meta,carton_now.decoded(raw))
                except Exception as exc:
                    if slot is not None:trial.solved("carton",False,error=type(exc).__name__,slot=slot)
                    raise
                elapsed=1000*(time.perf_counter()-start)
                self.carton_result=(signature,start,v,elapsed)
        finally:self.carton_gate.release()
        gen,cur,_,_=pipe.latest()
        age=meta["age_ms"]+1000*(time.perf_counter()-received)
        valid=(cur is not None and gen==meta["rx_generation"] and cur["generation"]==frame["generation"]
               and cur["calib_id"]==frame["cal"] and cur["cfg_epoch"]==frame["epoch"] and age<1000*self.fresh
               and pipe.auto_desk.state()["revision"]==meta["desk"]["revision"] and not self.other()
               and not pipe.stop.is_set() and not pipe.rx.failure and not self.closed)
        item=dict(v,key=meta["key"],frame=frame,ms=elapsed,shared=shared,host_ms=age,age_ms=age,
                  accuracy_verified=False,inherited_dimensions=False)
        if slot is not None:trial.solved("carton",valid,item,slot=slot)
        if not valid:return None,None
        return dict(meta,age_ms=age,hw_visible=False,exact_surface=False,exact_position=False,
                    carton_static=solver is not None,shots=dict(carton=item)),raw
