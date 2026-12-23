"""Optical-only instrument checks. Generates no files and opens no sockets."""
from dataclasses import replace
import dev_pixels
import json
import cv2
import numpy as np
from udp_contest_v9 import DTYPE
from geometry_v11 import panels
from geometry_v11.quality import target_grid as grid
from geometry_v11.studio import gauge

CAM=dict(fx=614.,fy=613.,baseline_mm=30.2,cx=320.,cy=240.,d_cx=0.)
BIND=(99,12345)
CENTER=np.array([4.,2.5,0.])


def fails(error,fn,*args):
    try:fn(*args)
    except ValueError as exc:
        if str(exc)!=error:raise AssertionError(f"{error} vs {exc}") from exc
    else:raise AssertionError(error+" accepted")


def pose(u,v,z,rx,ry,rz=0.):
    center=panels.rays(np.array([[u,v]]),CAM)[0]*z
    return cv2.Rodrigues(np.deg2rad([rx,ry,rz]))[0],center


def sample(pose,pitch=24,rng=None,cam=CAM):
    r,t=pose
    target=(grid.board(pitch)-pitch*CENTER)@r.T+t
    eyes=np.stack([panels.project(target,cam,i) for i in range(2)])
    if rng is not None:eyes+=rng.normal(size=eyes.shape,scale=.032)
    report,n,d=grid.check_corners(eyes,cam,pitch)
    if rng is None:
        assert max(map(abs,report["span_error_pct"]))<1.e-7
        assert abs(abs(d)-abs(r[:,2]@t))<1.e-4
        assert np.linalg.norm(n+r[:,2])<1.e-5
    return grid.Observation(eyes,report)


def scene(position,pitch=24):
    """Independent homographic rendering. A pixel center is at an integer."""
    r,t=position
    scale=76
    face=np.indices((7,10)).sum(axis=0)%2*226+14
    pic=cv2.resize(face.astype('u1'),None,fx=scale,fy=scale,interpolation=cv2.INTER_NEAREST)
    wh=np.asarray(pic.shape[::-1])
    src=np.float32([[0,0],[1,0],[1,1],[0,1]])*wh.astype('f')-.5
    corner=np.array([[-1.,-1.,0],[9.,-1.,0],[9.,6.,0],[-1.,6.,0]])
    world=(corner-CENTER)*pitch@r.T+t
    data=np.zeros((480,640),DTYPE)
    for eye,name in enumerate(("left","right")):
        dst=panels.project(world,CAM,eye)
        h=cv2.getPerspectiveTransform(src,dst.astype('f'))
        projected=cv2.warpPerspective(pic,h,(640,480),borderValue=240)
        data[name]=data["raw_"+name]=cv2.GaussianBlur(projected,(5,5),.81)
    yy,xx=np.indices(data.shape)
    dz=(xx-CAM["cx"])*r[0,2]/CAM["fx"]+(yy-CAM["cy"])*r[1,2]/CAM["fy"]+r[2,2]
    depth=(t@r[:,2])/dz
    data["disp_q"]=np.rint(64.*CAM["fx"]*CAM["baseline_mm"]/depth)
    data["conf"]=2
    return data


def pixels():
    f=scene(pose(322,248,685,-7,13,2))
    obs=grid.observe([f]*8,CAM,24)
    e=obs.report
    assert max(map(abs,e["span_error_pct"]))<1.2 and e["row_abs_px"][1]<.22
    q=e["native"]
    assert q["valid"]==q["inside"] and q["abs_px"][1]<.08
    print("synthetic pixels, span mm",np.round(e["measured_mm"],4),
          "vertical p95, Q6 p95",e["row_abs_px"][1],q["abs_px"][1])
    shifted=f.copy()
    shifted["right"]=np.roll(shifted["right"],1,axis=0)
    shifted["disp_q"]+=128
    bad=grid.observe([shifted]*8,CAM,24).report
    assert .8<bad["row_abs_px"][1]<1.2 and bad["raw_abs_px"][1]<.22
    assert bad["native"]["over_one_pct"]==100. and bad["native"]["offset_px"]>1.9
    missing=f.copy()
    missing["conf"]=0
    assert "abs_px" not in grid.observe([missing]*8,CAM,24).report["native"]
    fails("grid_moved",grid.observe,[f]*7+[shifted],CAM,24)
    fails("grid_frames",grid.observe,[f]*7,CAM,24)
    missing["left"]=121
    fails("grid_missing_left",grid.observe,[missing]*8,CAM,24)
    print("blank, movement, Q6 validity, right shift, disparity offset PASS")


def ident(i):
    f=16*i
    return dict(id=f,tick=str(900000*f),crc=f+1)


def calibrate():
    fixed=pose(323,247,650,23,19)
    a=sample(fixed)
    sample(fixed,18,cam=dict(CAM,d_cx=-.42))
    bad=a.raw.copy()
    bad[1,3,1]=1.
    fails("grid_cropped",grid.check_corners,bad,CAM,24)
    fails("grid_order",grid.check_corners,a.raw[::-1],CAM,24)
    fails("grid_pitch",grid.board,24.)
    wrong=grid.Observation(a.raw,grid.check_corners(a.raw,CAM,18)[0])
    fails("grid_check_pitch",gauge.update,None,"add",wrong,CAM,BIND,1.,ident(1))
    state,_=gauge.update(None,"add",a,CAM,BIND,1.,ident(1))
    fails("grid_same_pose",gauge.update,state,"add",a,CAM,BIND,2.,ident(2))
    fails("grid_same_pose",grid.fresh,replace(a,raw=a.raw[:,::-1]),[a])
    fails("grid_same_burst",gauge.update,state,"add",a,CAM,BIND,2.,ident(1))
    fails("grid_different_pitch",gauge.update,state,"add",wrong,CAM,BIND,2.,ident(2))
    fails("grid_expired",gauge.update,state,"add",a,CAM,(99,0),2.,ident(2))
    fails("grid_expired",gauge.update,state,"add",a,CAM,BIND,3000.,ident(2))
    fails("grid_coverage",grid.calibrate,[a]*20,CAM,24)
    rng=np.random.default_rng(38453)
    state=None
    for i in range(16):
        q=pose((165,246,390,478)[i%4],(126,200,285,350)[i//4],704+(i*137)%211,
               [13,-23,26,-10][i%4],[-22,16,-17,23][i//4],(i*7)%11-5)
        obs=sample(q,rng=rng)
        state,_=gauge.update(state,"add",obs,CAM,BIND,i,ident(i+1))
    assert grid.coverage(state.views)["sufficient"]
    st,_=gauge.update(state,"fit",None,CAM,BIND,20.,ident(20))
    assert abs(st.fit["baseline_mm"]-CAM["baseline_mm"])<.2
    assert st.fit["rms_px"]<.08
    fails("grid_locked",gauge.update,st,"add",a,CAM,BIND,22.,ident(22))
    newer,report=gauge.update(st,"validate",a,CAM,BIND,22.,ident(22))
    assert newer.views is st.views and newer.candidate is st.candidate and newer.tests==(a,)
    assert report["row_p95_px"]<.12 and report["span_max_pct"]<.7
    fails("grid_same_pose",gauge.update,newer,"validate",a,CAM,BIND,23.,ident(23))
    overview=gauge.overview(newer)
    assert not overview["applied"] and not overview["images_saved"]
    assert overview["comparison"]["span_max_pct"]==report["span_max_pct"]
    json.dumps(overview,allow_nan=False)
    print("fitted",len(st.views),"rms",st.fit["rms_px"],"B",st.fit["baseline_mm"],"new pose",report)
    return newer


def disconnected():
    """Gap between poses is safe. Gaps within a burst or clock reset are not."""
    from types import SimpleNamespace
    import time
    ident0=dict(id=4294967292,crc=8,tick=str(2**64-4500000),arrival=20.)
    ident1=dict(id=4,crc=9,tick=str(2700000),arrival=20.+8./30.)
    assert gauge.clock_matches(ident0,ident1)
    gauge.follow(ident0,ident1)
    assert not gauge.clock_matches(ident0,dict(ident1,tick="99999999999"))
    assert not gauge.clock_matches(ident0,dict(ident1,arrival=42.))
    assert not gauge.clock_matches(ident1,ident0)
    now=time.perf_counter()
    state=gauge.Set(BIND,now+20.,24,(),dict(ident0,arrival=now-8./30.))
    frame=dict(certificate={"tick":int(ident1["tick"])},cfg_epoch=BIND[0],
               calib_id=BIND[1],frame_id=ident1["id"],crc32=9,seconds=now,generation=28)
    series=[frame]*8
    rx=SimpleNamespace(closed=False,read=lambda t:(28,series,None,None))
    s=gauge.Survey(SimpleNamespace(rx=rx,fault=False))
    s.state=state
    assert s.invoke("read")["phase"]=="ready" and s.state is state
    series.pop()
    fails("missing_frames",s.invoke,"read")
    assert s.state is state
    series.append(frame)
    frame["calib_id"]+=1
    fails("grid_expired",s.invoke,"read")
    assert s.state is None
    s.state=state
    frame["calib_id"]-=1
    frame["certificate"]["tick"]=100000000
    fails("grid_expired",s.invoke,"read")
    assert s.state is None
    with s.lock:fails("busy",s.invoke,"read")
    print("clock rollovers, gap, camera change, reset, contention PASS")


def fixture():
    """Only synthetic numeric UI payloads, no live sockets or photos."""
    import contextlib,io
    with contextlib.redirect_stdout(io.StringIO()):
        checked=calibrate()
    initial=replace(checked,tests=(),checks=())
    poses=replace(initial,fit=None,candidate=None)
    f=scene(pose(320,280,720,-10,12,4))
    obs=grid.observe([f]*8,CAM,24)
    st,row=gauge.update(initial,"validate",obs,CAM,BIND,55.,ident(29))
    def body(source,**values):return dict(phase="ready",**gauge.overview(source),**values)
    example=dict(first=457,last=464,observation=obs.report)
    return dict(read=body(None),add=body(poses,**example),probe=body(None,**example),fit=body(initial),
                validate=body(st,test=row,**example),reset=body(None))


if __name__=="__main__":
    import sys
    cv2.setNumThreads(1)
    if sys.argv[1:]==["--fixture"]:
        print(json.dumps(fixture(),allow_nan=False))
    else:
        disconnected()
        calibrate()
        pixels()
        print("PASS optical gauge, candidate fit, independent poses, refusal")
