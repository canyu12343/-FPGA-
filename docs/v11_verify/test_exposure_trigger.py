"""Deterministic sensor timing and a real analytic two-face reconstruction, no camera."""
import time
from types import SimpleNamespace
from unittest.mock import patch
from test_studio_inspection import session, mg, rebind, config, cv2, require, reject
from geometry_v11.studio import exposure_trigger as mod


class Sensor:
    closed=False
    failure=None

    def __init__(self,segments,action=None):
        self.generation=1
        self.index=-1
        self.t=0.
        self.segments=segments
        self.action=action

    def read(self,now):
        self.index+=1
        if self.index==0:
            self.t=now
        if self.action:
            self.action(self)
        gen,frames=self.segments[min(self.index,len(self.segments)-1)]
        return gen,tuple(dict(f,seconds=self.t+(f["frame_id"]-100)/30.) for f in frames),30.,{}


class Clock:
    def __init__(self,sensor):
        self.sensor=sensor
        self.start=time.perf_counter()

    def perf_counter(self):
        return self.start+max(self.sensor.index,0)/30.


def run():
    cv2.setNumThreads(1)
    geom=mg.FrameGeometry(rebind(config()))
    frames={}
    for i in range(93,144,8):
        frames.update({f["frame_id"]:f for f in session(geom,i,206)})
    def span(a,b):
        return tuple(frames[i] for i in range(a,b+1))

    old=span(93,100)
    normal=[(1,span(i-7,i)) for i in range(100,109)]
    with_loss=[(1,old),(1,span(94,101)),(1,span(95,102)),(2,())]
    with_loss.extend((2,span(104,i)) for i in range(104,112))
    restarted=normal+[(1,span(i-7,i)) for i in range(109,117)]
    def check(rows,expected=None,action=None,motion=False):
        sensor=Sensor(rows,action)
        desk=mod.Trigger(SimpleNamespace(geom=geom,rx=sensor,fault=""),timeout=.85)
        calls=[]
        evaluate=desk._evaluate
        def watched(mode,gen,ring,req):
            calls.append([f["frame_id"] for f in ring])
            if motion and len(calls)==1:
                raise ValueError("moved_surface")
            return evaluate(mode,gen,ring,req)
        desk._evaluate=watched
        with patch.object(mod,"time",Clock(sensor)):
            try:
                # Hold the RLock through the second request, including immediate errors.
                with desk.guard:
                    s=desk.start("first")
                    reject(lambda:desk.start("first"),"busy")
                desk.job.join(15.)
                ready=desk.status()
                if expected:
                    require(ready["phase"]=="rejected" and ready["reason"]==expected and
                            not ready["has_report"],str(ready))
                    require(desk.read(s["request"])[1] is None,"rejected endpoint")
                else:
                    require(ready["phase"]=="ready",str(ready))
                    r,pixels=desk.read(s["request"])
                    ids=[f["id"] for f in r["frames"]]
                    require(ids==calls[-1] and ids[0]>100 and pixels==frames[ids[-1]]["raw"]
                          and r["outcome"]=="first" and r["acquisition"]["post_trigger"],"stale report")
                    require(r["acquisition"]["motion_restarts"]==int(motion),"motion retries")
                    require(r["acquisition"]["receiver_changes"]==int(rows[-1][0]==2),"loss metadata")
                    desk.start("clear")
                    require(desk.read(s["request"])[1] is None,"stale after clear")
                return calls
            finally:desk.close()

    require(check(with_loss)==[list(range(104,112))],"crossed an interruption")
    require(check(normal)==[list(range(101,109))],"included stale frame")
    require(check(restarted,motion=True)==[list(range(101,109)),list(range(109,117))],"overlap")
    check([(1,old)],"capture_timeout")
    check([(1,old),(2,(dict(frames[101],cfg_epoch=123456),))],"different_profile")
    check([(1,old),(2,(dict(frames[101],generation=-1),))],"different_profile")
    check([(1,old),(1,(dict(frames[101],certificate=dict(frames[101]["certificate"],tick=0)),))],
          "discontinuity")
    def disconnect(s):
        if s.index==2:s.closed=True
    check(normal,"camera_offline",disconnect)
    corrupt=list(normal)
    corrupt[-1]=(1,(*span(101,107),dict(frames[108],
                      certificate=dict(frames[108]["certificate"],loc_error=True))))
    require(len(check(corrupt,"unverified_locator"))==1,"retried non-motion error")
    sensor=Sensor([(1,old)])
    desk=mod.Trigger(SimpleNamespace(geom=geom,rx=sensor,fault=""))
    desk.start("measure")
    desk.close()
    require(not desk.job.is_alive() and not desk.status()["has_report"],"worker leak")
    print("PASS fresh trigger, gaps, single flight, movement retry, timeout, profile, reset, outage, veto, close")

if __name__=="__main__":
    run()
