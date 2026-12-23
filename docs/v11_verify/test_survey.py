"""The asynchronous stage cannot reuse a live number or accept an old request."""
from unittest.mock import patch
from concurrent.futures import Future
import zlib
from dev_pixels import cv2,np,require
from geometry_v11 import measure
from geometry_v11.studio import survey
from test_chart import sample,rig


def turn(j,seed,wire,*,origin=0,gen=1,cal=23,err=0):
    f=dict(xyz8=wire,xyz_crc=zlib.crc32(wire),cfg_epoch=99,frame_id=(origin+j)&0xffffffff,
           crc32=77+j,certificate=dict(tick=(900000*j+err)&0xffffffffffffffff),
           calib_id=cal,generation=1)
    m=dict(frame=measure.identity(f),hw=seed,origin="hardware",live=True,rx_generation=gen,
           dt=.1,dark=False,dim=False,loc_ok=True,loc_error=False,
           confidence_layout="axes_r4_q6_v11",cam=rig.CAM)
    return f,m


def check():
    cv2.setNumThreads(1)
    a,b,seed,wire=sample(0)
    candidate,ms=survey.acquire(a,rig.CAM,seed)
    require("plane" in candidate and "site" in candidate,"fixture")
    for d in (a,b):
        for z in d:z.flags.writeable=False
    def at(i,**options):
        return turn(i,seed,wire,**options)
    def code(i,**options):
        return survey.stamp(at(i,**options)[1])
    unit=survey.Proposals(background=False)
    marker=survey.Locator(unit)
    marker.enabled=False
    cases=0
    for params in (dict(gen=2),dict(cal=88),dict(err=400000),dict(origin=11)):
        unit.reset()
        unit.offer(candidate,code(0),unit.token,code(1,**params))
        require(not unit.anchor and not unit.site,"bad sequence")
        cases+=1
    unit.reset()
    for then in (0,19,300):
        unit.offer(candidate,code(0),unit.token,code(then))
        require(not unit.anchor and not unit.site,"clock age")
    unit.offer(candidate,code(0),unit.token-1,code(1))
    require(not unit.anchor and not unit.site,"epoch")
    for use_face in (False,True):
        for action in ("wrong_eye","covered","no_cloud","dark","bad_clock","reboot","generation","changed"):
            unit.reset()
            proposal=candidate if use_face else dict(site=candidate["site"],reasons={})
            unit.offer(proposal,code(0),unit.token,code(1))
            for j in (1,2,3,4):
                frame,meta=at(j)
                scene=b
                if j==4:
                    if action=="wrong_eye":
                        scene=(b[0],np.flipud(b[1]),*b[2:])
                    if action=="covered":
                        scene=(*b[:2],np.zeros_like(b[2]),b[3])
                    if action=="no_cloud":frame["xyz_crc"]^=1
                    if action=="dark":meta["dark"]=True
                    if action=="bad_clock":frame,meta=at(j,err=510000)
                    if action=="reboot":frame,meta=at(j,cal=28)
                    if action=="generation":frame,meta=at(j,gen=2)
                    if action=="changed":scene=(*b[:2],b[2]//2,b[3])
                result=unit.update(meta,scene)
                slot=marker.update(frame,meta,result,scene)
                require(slot["available"]==(j==3),str((j,action,slot.get("reason"),result.get("reason"))))
                if j==3:
                    require(result["stable"]==use_face and slot["token"]==meta["frame"] and
                            slot["source"]==("plane" if use_face else "patch"),"not current")
                elif j==4 and action!="no_cloud":
                    require(not result["stable"],"stale face")
            cases+=1
    # Normal uint32 frame wrap.
    unit.reset()
    opts=dict(origin=0xfffffffe)
    unit.offer(candidate,code(0,**opts),unit.token,code(1,**opts))
    for j in (1,2,3):
        m=unit.update(at(j,**opts)[1],b)
        require(m["stable"]==(j==3),"wrap")
    unit.close()
    # A slow job survives multiple newer frames. It must not produce a queue
    # or publish its result after an intervening loss of the receiver.
    unit=survey.Proposals()
    try:
        pause=Future()
        with patch.object(unit.pool,"submit",return_value=pause) as planned:
            for j in range(8):
                require(not unit.update(at(j)[1],a)["stable"],"waiting")
            require(planned.call_count==1,"unbounded queue")
            unit.reset()
            pause.set_result((candidate,ms))
            frame,meta=at(8)
            meta["hw"]=None
            require(not unit.update(meta,a)["stable"] and not unit.anchor and
                    unit.stats["expired"]==1,"orphan")
    finally:
        unit.close()
    print("PASS",cases,"changes plus rollover, expiry, one pending exposure and orphan refusal")


if __name__=="__main__":
    check()
