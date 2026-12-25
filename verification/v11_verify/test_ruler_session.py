"""Loopback boundary, expiry, sensor identity and teardown without opening a camera."""
from http.client import HTTPConnection
from contextlib import closing
import json
from types import SimpleNamespace
import threading
import time
from unittest.mock import patch
import numpy as np
from dev_pixels import require
from geometry_v11.studio import guide_session as api,server


class Inert:
    def selected(self,index):
        require(0<=index<27,"bad_index")
        raw=np.frombuffer(bytes([index+1])*127,np.uint8)
        return [raw]*8,dict(fx=605.)


def post(station,path,fields=(),kind="same-origin",status=200):
    headers=[("Content-Length","0"),("Origin",station.origin),
             ("Sec-Fetch-Site",kind),("X-OmniStereo","studio-v11"),*fields]
    with closing(HTTPConnection("127.0.0.1",station.server_port,timeout=7)) as http:
        http.putrequest("POST","/ruler/"+path)
        for k,v in headers:http.putheader(k,v)
        http.endheaders()
        res=http.getresponse()
        data=res.read()
        require(res.status==status,"unexpected status "+str(res.status)+" "+path)
        if status!=200:return
        if not res.headers["content-type"].startswith("application/octet-stream"):return json.loads(data)
        n=int.from_bytes(data[:4],"little")
        a=json.loads(data[4:4+n])
        require(api.zlib.crc32(data[4+n:])==a["sensor_crc"] and
                not a["live"] and a["origin"]=="development" and a["frames"]==8,
                "incorrect envelope")
        return a


def endpoint(s):
    def go(name,*a,**kw):return post(s,name,*a,**kw)
    for bad in ("open/../live","open/2?path=x","open/-1","open/100","edit","hint-corner/"):
        go(bad,status=404)
    for hdr in ("Content-Length","Host","Origin","X-OmniStereo","Sec-Fetch-Site","Transfer-Encoding"):
        go("open/1",[(hdr,"1")],status=403)
    go("open/1",kind="cross-site",status=403)
    require(go("open/camera")["reason"]=="guide_offline","fabricated hardware")
    for i in ("27","99","01"):
        require(go("open/"+i)["phase"]=="rejected","bad index")
    a=go("open/0")
    req=[("X-Guide",a["token"])]
    taps=[("X-Pixels","20,30,40,50,60,70,80,90")]
    for headers in [[],req,taps,req*2+taps,req+taps*2,req+[("X-Pixels","12,0")],
                    req+[("X-Pixels","-1,0,1,0,1,0,1,0")],req+[("X-Pixels","12,0,4.0,2,1,2,3,7")]]:
        go("face",headers,status=400)
    for key in ("release","hint-corner","hint-face"):
        go(key,req+taps,status=400)
    go("open/2",req,status=400)
    for key in ("face","corner"):
        resp=go(key,req+[("X-Pixels","640,480,0,0,1,2,3,4")])
        require(resp==dict(phase="rejected",reason="guide_pixels"),"limits")
    b=go("open/26")
    require(b["token"]!=a["token"],"reuse")
    require(go("release",req)["reason"]=="guide_expired","old release")
    req=[("X-Guide",b["token"])]
    with s.ruler.lock:
        require(go("face",req+taps)["reason"]=="busy","concurrent solve")
    require(go("release",req)["phase"]=="released" and s.ruler.active is None,"release")
    require(go("corner",req+taps)["reason"]=="guide_expired","replay")
    t=go("open/4")["token"]
    s.ruler.active.expires=time.perf_counter()-.01
    require(go("hint-face",[("X-Guide",t)])["reason"]=="guide_expired" and
            s.ruler.active is None,"timeout")
    go("open/5")
    s.ruler.active.expires=time.perf_counter()-.01
    s.service_actions()
    require(s.ruler.active is None,"idle expiry")


def identity():
    # During a frozen inspection we may miss frames but never change rig.
    a=dict(id=0xffffffff,tick=(1<<64)-450000,arrival=80.,epoch=99,generation=4,cal=8,crc=1)
    b=dict(a,id=0,tick=450000,arrival=80.+1/30,crc=2)
    unit=api.Session(None,None)
    unit.head=lambda:(b,None)
    for good in (a,b):
        obj=SimpleNamespace(source=a,expires=time.perf_counter()+2.)
        unit.active=obj
        with patch.object(unit,"head",return_value=(good,None)):unit.check(obj)
    for bad in (dict(b,epoch=98),dict(b,cal=9),dict(b,generation=3),dict(b,id=1),
                dict(b,arrival=30.),dict(a,crc=9),dict(a,id=5000)):
        obj=SimpleNamespace(source=a,expires=time.perf_counter()+2.)
        unit.active=obj
        try:
            with patch.object(unit,"head",return_value=(bad,None)):unit.check(obj)
        except ValueError as e:
            require(str(e)=="guide_expired" and unit.active is None,"expiry path")
        else:raise AssertionError("source drift")
    require(api.selection("0,0,639,0,639,479,0,479").shape==(4,2),"sensor rectangle")


def bursts():
    unit=api.Session(SimpleNamespace(rx=SimpleNamespace(closed=False),fault=""),None)
    def exposure(seq,n,revision=99):
        return dict(id=seq,cal=4,epoch=revision,generation=1,arrival=seq/30.,
                    tick=900000*seq,crc=seq),list(range(seq-n+1,seq+1))
    with patch.object(unit,"head",side_effect=[ValueError("missing_frames"),exposure(1,1),
                 exposure(7,7),exposure(9,1),exposure(16,8)]):
        sample,ordered=unit.capture(.5)
        require(ordered==list(range(9,17)) and sample["id"]==16,"noncontiguous acquisition")
    try:
        with patch.object(unit,"head",return_value=exposure(9,7)):unit.capture(.025)
    except ValueError as err:require(str(err)=="missing_frames","timeout")
    else:raise AssertionError("partial frames")
    try:
        with patch.object(unit,"head",side_effect=[exposure(1,1),exposure(9,8,98)]):unit.capture(.5)
    except ValueError as err:require(str(err)=="guide_expired","changed revision")
    else:raise AssertionError("crossed revision")


def consecutive():
    unit=api.Session(SimpleNamespace(rx=SimpleNamespace(closed=False),fault="",geom=None),None)
    def exposure(n,epoch=99):
        seq=(n-7)&0xffffffff
        return dict(id=seq,cal=4,epoch=epoch,generation=1,arrival=n/30.,tick=n*900000,
                    crc=seq),list(range(n-7,n+1))
    # 1st ring predates the button, then an overlapping ring, one real
    # motion, two re-reads, finally a disjoint motionless group.
    trial=[exposure(n) for n in (0,5,8,8,15,16)]
    with patch.object(unit,"head",side_effect=trial),patch.object(api.inspection,
            "frames8",side_effect=[ValueError("moved_surface"),("last",0.)]) as get:
        f,ring,frames,skips=unit.capture(3.,stationary=True)
        require(f["id"]==9 and frames=="last" and ring==list(range(9,17)) and skips==1,
                "first fresh stable group")
        require([k.args[0] for k in get.call_args_list]==[list(range(1,9)),ring],"overlap")
    for cause in ("unverified_locator","poor_signal","unsynchronized","discontinuity"):
        try:
            with patch.object(unit,"head",side_effect=[exposure(0),exposure(8)]),patch.object(
                    api.inspection,"frames8",side_effect=ValueError(cause)):
                unit.capture(2.,stationary=True)
        except ValueError as exc:require(str(exc)==cause,"retried sensor failure")
        else:raise AssertionError("invalid frames")
    times=iter([0.,0.,.2,.8,1.2])
    try:
        with patch.object(unit,"head",side_effect=[exposure(n) for n in (0,8,16,24)]),patch.object(
                api.inspection,"frames8",side_effect=ValueError("moved_surface")),patch.object(
                api.time,"perf_counter",side_effect=lambda:next(times)):
            unit.capture(1.,stationary=True)
    except ValueError as exc:require(str(exc)=="moved_surface","timeout reason")
    else:raise AssertionError("accepted moving group")
    unit.active=object()
    try:
        with patch.object(unit,"head",side_effect=[exposure(0),exposure(8,98)]):
            unit.start("camera")
    except ValueError as exc:require(str(exc)=="guide_expired" and unit.active is None,"invalidated")
    else:raise AssertionError("kept expired ring")


def test():
    identity()
    bursts()
    consecutive()
    with server.Server(None,None,Inert(),0) as station:
        serving=threading.Thread(target=station.serve_forever,daemon=True)
        serving.start()
        try:endpoint(station)
        finally:
            station.shutdown()
            serving.join(10.)
    print("PASS session, wire, origin, expiry, clock rollover and exposure identity")


if __name__=="__main__":test()
