"""Host-only deterministic cadence, clock-swap and geometry tests. No board I/O."""
from types import SimpleNamespace
from test_studio_inspection import session, mg, rebind, config, cv2, require, reject, np, time
from geometry_v11.studio import (cadence, exposure_trigger, gauge, survey, stream, inspection,
                                  ground_link, high_exposure)
from geometry_v11 import measure
from swift_build import RATE, INTERVAL


def clock_tests():
    def row(index,step,high):
        line=1306 if high else 1828
        return dict(frame_id=(0xfffffffc+index)&0xffffffff,seconds=float(5+index*step/27000000),
                    certificate=dict(tick=(round(index*step)-1000)&0xffffffffffffffff,
                        line_l=line,line_r=line,skew_lines=.1,found=False,loc_error=False,invalid=1,
                        excluded=1,alert_ms=22.,location_ms=24.,commit_ms=24.))
    for kind,step in [(30,899517),(42,INTERVAL)]:
        stats=stream.Rates(kind)
        rows=[row(i,step,kind==42) for i in (0,1,2,4,5,6)]
        stats.ingest(rows)
        report=stats.report()
        require(report["expected"]==7 and report["totals"]["missing"]==1 and
                abs(report["hardware_hz"]-27000000/float(step))<.001 and
                abs(report["rx_hz"]-report["hardware_hz"]*5./6)<.001,"frequency accounting")
        corrupt=stream.Rates(kind)
        corrupt.ingest([row(i,899517 if kind==42 else INTERVAL,kind==42) for i in (0,1)])
        require(not corrupt.valid_span and corrupt.totals["bad_clock"]==1,"cross-rate clock")
        if kind==42:
            reject(lambda:stats.ingest([row(9,step,False)]),"camera_line_clock")
        else:
            reject(lambda:stats.ingest([row(9,step,True)]),"camera_rate")
        stale=survey.intervals((1,2,642512,kind),(1,1,0,kind))
        require(stale==(1 if kind==42 else None),"survey frequency")
    require(survey.intervals((1,2,642512,42),(1,1,0,30)) is None,"cross rate")
    require(not cadence.interval(1,0,42) and not cadence.interval(642512,1,30) and
            not cadence.interval(899517,1,42) and not cadence.interval(642512,1,None),
            "bad interval accepted")
    print("PASS two rates, rollover, lost-frame denominator and clock change veto")


def exercise():
    # Original analytic image fixture plus explicit high-rate timestamps.
    # This is a host boundary test. The independent DVP arm exercises E99 on wire.
    model=mg.FrameGeometry(rebind(config()))
    def high(first,width):
        frames=session(model,first,width)
        for f in frames:
            index=f["frame_id"]
            f.update(cfg_epoch=99,seconds=100.+float(index/RATE))
            f["certificate"].update(tick=round(index*INTERVAL),line_l=1306,line_r=1305)
        return frames
    def identity(f):
        require(f["cfg_epoch"]==99 and f["calib_id"]==model.wire.calib_id,"test profile")
        model.identity(dict(f,cfg_epoch=model.wire.epoch))
    geom=SimpleNamespace(wire=SimpleNamespace(epoch=99),capture_class=42,cam=model.cam,identity=identity)
    a,b=high(100,206),high(170,84)
    # Never concatenate two incomplete eight-frame bursts.
    reject(lambda:cadence.order(a[:-1],geom),"eight_native_frames_required")
    reject(lambda:cadence.order(a[:3]+a[2:-1],geom),"discontinuity")
    fault=dict(a[3],certificate=dict(a[3]["certificate"],line_r=1828))
    reject(lambda:cadence.order(a[:3]+[fault]+a[4:],geom),"camera_line_clock")
    bad=dict(a[3],certificate=dict(a[3]["certificate"],skew_lines=1.5))
    reject(lambda:cadence.frames8(a[:3]+[bad]+a[4:],geom),"unsynchronized")
    av=exposure_trigger.stamp(a[-1],geom)
    bv=exposure_trigger.stamp(b[-1],geom)
    require(gauge.clock_matches(av,bv) and not gauge.clock_matches(av,dict(bv,capture_class=30)),
            "trigger profile separation")
    ref=ground_link.Reference.record(SimpleNamespace(cam=geom.cam),a[-1],5,geom)
    require(ref.checked(b[-1],5,geom.cam) is ref.background,"reference validation")
    desk=exposure_trigger.Trigger(SimpleNamespace(geom=geom))
    try:
        first,anchor,_=desk._evaluate("first",5,a,"analytic-a")
        require(first["outcome"]=="first" and first["box"] is None,"single face")
        desk.first=inspection.Timed(anchor,time.perf_counter()+60.)
        result,_,_=desk._evaluate("adjacent",5,b,"analytic-b")
        require(result["outcome"]=="two_poses" and result["frames"][-1]==result["frame"] and
                result["capture_class"]==42 and result["live"] is False and not result["accuracy_verified"],
                "false live claim or wrong endpoint")
        dims=np.asarray(result["box"]["dims"])
        require(np.max(abs(dims-[206.,84.,120.]))<1.,"analytic prism")
        require(all(s["tick"]==str(f["certificate"]["tick"]) for s,f in zip(result["frames"],b)),
                "sensor timestamps rewritten")
        print("PASS synthetic 42 Hz profile, motion guards, two observed faces and measured box",dims.round(3))
    finally:
        desk.close()


if __name__=="__main__":
    cv2.setNumThreads(1)
    clock_tests()
    exercise()
