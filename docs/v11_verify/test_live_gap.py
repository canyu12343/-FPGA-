"""Transient reset in a live long-poll is not permission to re-display a frame."""
from test_station import Synthetic,Feed,compose,mg,rebind,config,dash,time
from geometry_v11.panels import need


class Gap(Synthetic):
    def start(self,frames):
        self.waits=frames
        self.calls=0
        return self

    def read(self,now):
        self.calls+=1
        self.stale=self.calls<=self.waits
        return super().read(now)


def check():
    cam=mg.FrameGeometry(rebind(config()))
    s=Feed()
    f=compose(cam,s.q,s.conf,*s.pair)
    rx=Gap(f)
    pipe=dash.Pipeline(rx,cam,methods=())
    pipe.hz=30.
    rx.start(2)
    out,raw=pipe.get("prior","live",.08)
    need(rx.calls>=3 and out["key"]==dash.tag(f) and out["live"] and raw is f["raw"],"lost recovery")
    rx.start(1)
    need(pipe.get(dash.tag(f),"live",.02)==(None,None),"previous frame repeated")
    for state in ("closed","fault","stop","budget","expired","initial","status","rigid","direct"):
        rx.start(10000)
        rx.closed=state=="closed"
        rx.failure="fault" if state=="fault" else ""
        if state=="stop":pipe.stop.set()
        original=rx.read
        if state=="expired":
            rx.start(0)
            rx.read=lambda now:original(now-dash.FRESH-.1)
        start=time.perf_counter()
        duration=.02 if state=="budget" else 0. if state=="direct" else .08
        out,raw=pipe.get("" if state=="initial" else "prior",
                         state if state in ("status","rigid") else "live",duration)
        elapsed=time.perf_counter()-start
        need(out["live"] is False and out["failed"]==(state=="fault") and raw is None,state)
        need(rx.calls==1 if state!="budget" else elapsed>=duration and rx.calls>=2,state+" poll")
        pipe.stop.clear()
        rx.read=original
    print("PASS empty relay, same exposure, closed, failure, stop, stale, budget, no side effects")


if __name__=="__main__":check()
