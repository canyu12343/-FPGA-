"""Offline station qualification with actual OSC9 bytes and labelled artificial unit fixtures."""
from pathlib import Path
import sys,struct,math,hashlib,json,tempfile
from types import SimpleNamespace
from concurrent.futures import Future
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
from contest_station_v9 import Tasks,profile,sample,cv2,np,LiveSurface
from contest_view_v9 import Dashboard,PointView,point_of_click,here,DEPTH,W,H,zbuf
from contest_geometry_v9 import measured_points,box_pose,at_pixel,location,measure,bound_model
from contest_record_v9 import sample_id
from contest_audit_v9 import box_evidence
from contest_record_v9 import Receiver,Profile,Session,qualify,receipt,save_sample,verify_sample,SOURCE,new_run
from check_contest_stream import SIM,SMOKE,load,packets,ROOT
from test_contest_receiver import change
from unittest.mock import patch

CAM=dict(fx=600.,fy=600.,cx=320.,cy=240.,baseline_mm=30.,d_cx=0.)
LOCK=SimpleNamespace(cam=CAM,profile=Profile(640,480,44,1,False),check=lambda:None,signature=["test"])
BOX=dict(plane_n=[0.,-1.,0.],plane_d=120.,center_table_mm=[1000.,0.],yaw_rad=0.,dims_xy_mm=[200.,130.],
         H_mm=100.,L_mm=200.,W_mm=130.,fit={"accepted":True},publishable=True,valid=True)


def need_error(fn,label):
    try:fn()
    except ValueError as exc:
        assert label in str(exc),(label,str(exc))
        return
    raise AssertionError(label)


def station(wire,f,tmp):
    frames=list(packets(wire))
    rx=Receiver(Profile())
    def send(j,now):
        for i,p in enumerate(frames):
            if j!=0:
                p=change(p,4,struct.pack(">I",j+1))
                if i==1599:p=change(p,32,struct.pack(">Q",f["certificate"]["tick"]+900000*j))
            rx.ingest(p,SOURCE,now+i*.000015)
    session=Session(tmp,Profile(),None)
    send(0,1.)
    a,b,_,counts=rx.read(1.03)
    assert len(b)==1 and b[0]["raw"]==f["raw"] and counts=={"complete":1}
    session.shown(b[0])
    session.shown(b[0])
    assert session.collect(rx)==0
    for j in range(1,8):send(j,1.+j/30)
    gen,burst,hz,counts=rx.read(1.26)
    assert gen==a and len(burst)==8 and abs(hz-30)<.001 and session.collect(rx)==30.
    assert counts=={"complete":8} and len(session.rows)==8
    rx.ingest(frames[0][:-1],SOURCE,1.27)
    assert rx.read(1.27)[1]==()
    send(10,1.33)
    assert len(rx.read(1.37)[1])==1 and rx.gen>gen
    assert not rx.read(1.75)[1]
    end=session.finish(rx,1.75,"")
    assert end["unique_display_submissions"]==1 and not end["passed_transport"]
    assert "stale" in end["issues"] and "continuity" in end["issues"] and "wire" in end["issues"]
    print("PASS 14400 OSC9 datagrams, 8 consecutive, duplicate render, truncated packet, ID gap, stale link")
    return burst


def scoring(f):
    rows=[dict(receipt(f),frame_id=i,generation=0,seconds=i/30.,
               certificate=dict(f["certificate"],tick=i*900000)) for i in range(301)]
    def qualify_rows():return qualify(rows,{"complete":301},{},10.002)
    out=qualify_rows()
    assert out["passed_transport"] and not out["calibrated"] and not out["field_accuracy_verified"],out
    rows[-1]["certificate"]["tick"]+=1
    assert "capture_under_30" in qualify_rows()["issues"]
    rows[-1]["certificate"]["tick"]-=1
    rows[4]["certificate"]["dt_cyc"]=-1801
    rows[27]["certificate"]["alert_ticks"]=1350001
    rows[40]["certificate"]["loc_ok"]=False
    rows[50]["frame_id"]+=1
    issues=qualify_rows()["issues"]
    assert {"over_one_line","alert_over_50ms","ccl_failure","continuity"}<=set(issues)
    assert not qualify([],{},None,0.)["passed_transport"]
    print("PASS admission gates for timestamps, LED delay, exact phase, CCL, coverage and gaps")


def synthetic(frame):
    # Unit tests only. These descriptors are never copied to a live station or board.
    c=dict(frame["certificate"],found=True,x0=125,y0=110,x1=334,y1=226,x_mm=120,y_mm=10,z_mm=1200,
           global_alert=0,sectors=[0,0,0,0,0],status=0xd000)
    return dict(frame,calib_id=44,flags=15,certificate=c)


def geometry(f,frames,tmp):
    assert profile(LOCK)==LOCK.profile and location(f) is None
    need_error(lambda:measure([f],None),"uncalibrated")
    need_error(lambda:measure([f],LOCK),"wrong_profile")
    need_error(lambda:measured_points(f,CAM),"uncalibrated")
    need_error(lambda:at_pixel(f,-1,260,None),"outside")
    assert at_pixel(f,375,242,None)["reason"]=="uncalibrated"
    test=synthetic(f)
    need_error(lambda:measure([test],LOCK,numeric="analytic"),"offline_only_kernel")
    assert location(test)["u"]==229.5 and location(test)["xyz_mm"]==[120,10,1200]
    q=np.full((480,640),1152,"<u2")
    c=np.full_like(q,2,dtype="u1")
    q[0,1]=65535
    q[0,2]=0
    c[0,3]=18
    c[0,4]=1
    artificial=dict(test,disp_q=q,conf=c)
    v=at_pixel(artificial,380,210,CAM)
    assert (v["x_mm"],v["y_mm"],v["z_mm"])==(100.,-50.,1000.) and v["d_px"]==18.
    assert math.isclose(v["range_mm"],math.sqrt(1012500))
    assert at_pixel(artificial,71,98,dict(CAM,d_cx=3.))["z_mm"]==1200.
    assert at_pixel(artificial,71,98,dict(CAM,d_cx=18.))["reason"]=="infinite"
    for k in (1,2,3,4):assert "z_mm" not in at_pixel(artificial,k,0,CAM)
    xyz,gray,d=measured_points(artificial,CAM,1)
    assert len(xyz)==307196 and len(gray)==len(d) and np.all(xyz[:,2]==1000)
    p=box_pose(BOX,CAM)
    assert np.allclose(p["xyz_mm"],[0.,70.,1000.]) and np.allclose(p["image_center"],[320.,282.])
    assert len(p["corners_px"])==8
    tilted=dict(BOX,plane_n=[0.,-.93,-math.sqrt(1-.93**2)],dims_xy_mm=[130.,200.],yaw_rad=.46)
    for box in (BOX,tilted):
        pose=box_pose(box,CAM)
        v=np.array(pose["corners_xyz_mm"])
        assert np.allclose(v.mean(0),pose["xyz_mm"])
        assert np.allclose([np.linalg.norm(v[j]-v[0]) for j in (4,2,1)],box["dims_xy_mm"]+[box["H_mm"]])
        assert np.allclose(v[:,:2]/v[:,2:]*600+[320,240],pose["corners_px"])
    need_error(lambda:box_pose(dict(BOX,W_mm=100),CAM),"inconsistent_cuboid")
    burst=[synthetic(s) for s in frames]
    need_error(lambda:measure(burst[:7],LOCK),"burst_length")
    need_error(lambda:measure(burst[:7]+[burst[6]],LOCK),"frame_gap")
    need_error(lambda:measure(burst[:7]+[dict(burst[7],generation=3)],LOCK),"frame_gap")
    import metrology_v9
    with patch.object(metrology_v9,"measure_box_v9",return_value=BOX) as fn:
        for view in (burst[-1:],burst):
            result=measure(view,LOCK,numeric="cached")
            assert fn.call_args.kwargs["numeric"]==result["numeric"]=="cached"
            assert result["volume_cm3"]==2600 and not result["field_verified"]
            by_key={sample_id(item):item for item in view}
            box_evidence(result,by_key)
            need_error(lambda:box_evidence(result,{}),"burst_source")
            bad=np.array(result["corners_xyz_mm"])
            bad[5,0]+=.12
            bad[7,0]-=.12
            need_error(lambda:box_evidence(dict(result,corners_xyz_mm=bad.tolist()),by_key),"box_shape")
            assert bound_model(view[-1],result) and not bound_model(view[-1],dict(result,superseded=True))
            if len(view)==8:
                keys=result["frame_keys"].copy()
                keys[3],keys[4]=keys[4],keys[3]
                need_error(lambda:box_evidence(dict(result,frame_keys=keys),by_key),"burst_gap")
            actual=fn.call_args.args[2]
            keep=(f["disp_q"]>0)&(f["disp_q"]<6144)&((f["conf"]&18)==2)
            assert np.all(actual[~keep]==65535) and np.array_equal(actual[keep],f["disp_q"][keep])
        before=fn.call_count
        moving=test["left"].copy()
        moving[122:342,213:500]=0
        noisy=burst[:-1]+[dict(burst[-1],left=moving)]
        r=measure(noisy,LOCK)
        assert "reason" in r and fn.call_count==before
    actual=measure([test],LOCK)
    assert "reason" in actual or "dimensions_mm" in actual
    print("PASS XYZ, volume units, measured-only mask, 1/8 frame route, gap and motion rejection, unmodified solver executed")
    info=sample(tmp,test,LOCK)
    data=verify_sample(tmp/(info["name"]+".json"))
    path=tmp/info["ply"]
    header,points=path.read_bytes().split(b"end_header\n")
    assert len(points)==15*info["points"] and data["calib_id"]==44
    path=tmp/(info["name"]+".osc9")
    with path.open("r+b") as stream:stream.write(bytes([test["raw"][0]^1]))
    need_error(lambda:verify_sample(path.with_suffix(".json")),"sample_content")
    need_error(lambda:new_run(ROOT/"01_code/bad"),"output")
    return burst[-1],result


def ui(f,test,result,png):
    d=Dashboard(None)
    a=d.draw(f,simulation=True)
    assert a.shape==(H,W,3) and d.draw(None).shape==a.shape
    x,y,w,h=DEPTH
    xx=[point_of_click(i+x,y)[0] for i in range(w)]
    yy=[point_of_click(x,j+y)[1] for j in range(h)]
    assert set(xx)==set(range(640)) and set(yy)==set(range(480))
    assert point_of_click(x+w,y+h) is None and point_of_click(35,163) is None
    raster=np.arange(640*480,dtype="f").reshape(480,640)
    assert np.array_equal(cv2.resize(raster,(w,h),interpolation=cv2.INTER_NEAREST_EXACT),raster[np.ix_(yy,xx)])
    assert all(point_of_click(*here(DEPTH,i,240))==(i,240) for i in range(640))
    assert all(point_of_click(*here(DEPTH,320,i))==(320,i) for i in range(480))
    d.choose(1)
    b=d.draw(f,simulation=True)
    d.choose(2)
    c=d.draw(f,simulation=True)
    assert np.mean(a!=b)>.22 and np.mean(b!=c)>.22
    d.choose(0)
    d.uv=(375,242)
    if png:
        pane=d.draw(f,simulation=True,note="仅作界面预览  /  未连接开发板")
        assert cv2.imwrite(str(png),pane)
    calibrated=Dashboard(CAM)
    calibrated.uv=d.uv
    calibrated.draw(test,30.,30.,result=result,simulation=True)
    cloud=PointView()
    waiting=cloud.draw(f,d)
    clean=cloud.draw(test,calibrated,simulation=True)
    cloud.turn(.37,-.20)
    cloud.magnify(2)
    changed=cloud.draw(test,calibrated,simulation=True)
    assert np.mean(clean!=changed)>.1 and np.mean(clean!=waiting)>.07
    cloud.focus(result,CAM)
    plain=cloud.draw(test,calibrated,simulation=True)
    outline=cloud.draw(test,calibrated,simulation=True,model=result)
    assert np.count_nonzero(plain[145:680]!=outline[145:680])>300
    for name in ("frame_id","generation","crc32","calib_id","cfg_epoch"):
        next_frame=dict(test,**{name:test[name]+1})
        need_error(lambda:cloud.draw(next_frame,calibrated,model=result),"fit_frame_identity")
    shifted=dict(test,certificate=dict(test["certificate"],tick=test["certificate"]["tick"]+1))
    need_error(lambda:cloud.draw(shifted,calibrated,model=result),"fit_frame_identity")
    print("PASS metric cuboid, reprojected corners, burst audit, frame-locked wireframe and stale input rejection")
    assert np.array_equal(zbuf(10,10,np.array([1,1,0]),np.array([4,4,2]),np.array([2.,1.,3.])),[1,2])
    # A float64 pivot creates projected depths which cannot be represented exactly as float32.
    depth=np.array([3.000000013,3.000000012,3.000000011],dtype=np.float64)
    assert np.array_equal(zbuf(10,10,np.array([1,1,2]),np.array([4,4,2]),depth),[1,2])
    print("PASS 307200 selectable coordinates, 3 palettes, independent metric view, rotating/zoomable cloud, nearest z-buffer")


def race(test,result):
    items=[]
    promise=Future()
    def submit(*a,**options):
        assert options==dict(numeric="cached")
        return promise
    worker=Tasks(SimpleNamespace(submit=submit),SimpleNamespace(action=items.append),LOCK)
    worker.poll(1,(test,))
    worker.request("fit",[test])
    assert worker.future==promise
    worker.poll(2,())
    promise.set_result(dict(last=test["frame_id"],n=1))
    worker.poll(2,(test,))
    assert worker.result is None and items[-1]["superseded"]
    worker.result={"test":1}
    worker.bind(3)
    assert worker.result is None
    promise=Future()
    worker.request("fit",[test])
    result=dict(result,n=1,first=test["frame_id"],fingerprints=[test["crc32"]],frame_keys=[sample_id(test)])
    promise.set_result(result)
    worker.poll(3,(dict(test,frame_id=test["frame_id"]+1),))
    assert worker.fit_pair[0] is test and worker.fit_pair[1] is result
    worker.poll(3,())
    assert worker.fit_pair is None and worker.result is None
    promise=Future()
    worker.request("fit",[test])
    worker.poll(3,())
    promise.set_result(dict(result))
    worker.poll(3,(test,))
    assert worker.result is None and worker.fit_pair is None and items[-1]["superseded"]
    worker.bind(4)
    assert worker.fit_pair is None
    print("PASS late solver output discarded on new generation or same-generation timeout")


def surface(f,test):
    items=[]
    record=SimpleNamespace(action=items.append)
    active=LiveSurface(LOCK,record)
    assert LiveSurface(None,record).read(0,f) is None and not items
    need_error(lambda:active.read(0,f),"wrong_profile")
    need_error(lambda:active.read(0,dict(test,certificate=dict(test["certificate"],dt_cyc=99999))),"out_of_sync")
    y,x=np.mgrid[:480,:640]
    q=np.rint((y*.067+7)*64).astype("u2")
    q[145:279,165:350]+=320
    gray=np.full_like(q,119,dtype="u1")
    cam=dict(test,disp_q=q,conf=np.full_like(gray,2),left=gray,right=gray,seconds=1.)
    # A Q6 island pasted onto two featureless rasters cannot establish elevation.
    with patch("contest_station_v9.time",SimpleNamespace(perf_counter=lambda:1.04)):
        no_texture=active.read(5,cam)
        assert not no_texture["found"] and "xyz_mm" not in no_texture
    items.clear()
    rng=np.random.default_rng(92533)
    base=cv2.GaussianBlur(rng.normal(103.,40.,x.shape).astype("f"),(5,5),.85)
    bright=np.clip(base+63,0.,255.)
    inside=(x>=165)&(x<350)&(y>=145)&(y<279)
    def eye(im,shift):
        return cv2.remap(im,(x+y*.067+7+shift).astype("f"),y.astype("f"),cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_REFLECT)
    left=np.where(inside,bright,base).astype("u1")
    right=np.where(eye(inside.astype("f"),5)>.5,eye(bright,5),eye(base,0)).astype("u1")
    cam=dict(cam,left=left,right=right,crc32=cam["crc32"]^1)
    # Patch the timestamp of this fixture only. The real geometry still executes.
    with patch("contest_station_v9.time",SimpleNamespace(perf_counter=lambda:1.04)):
        a=active.read(5,cam)
        assert active.read(5,cam) is a and len(items)==1 and a["found"]
        assert a["last_packet_to_result_ms"]==40 and a["end_to_end_ms"] is None
        assert active.read(6,None) is None
        assert active.read(6,dict(cam,seconds=.1))["reason"]=="stale"
    dash=Dashboard(CAM)
    base=dash.draw(cam,simulation=True)
    box=dash.draw(cam,simulation=True,target=a)
    assert not np.array_equal(box,base)
    for key in ("generation","frame_id","crc32","cfg_epoch"):
        next_frame=dict(cam,**{key:cam[key]+1})
        assert np.array_equal(dash.draw(next_frame,simulation=True),dash.draw(next_frame,simulation=True,target=a))
    print("PASS calibrated surface overlay, same-frame identity, profile, phase, stale and split-clock guards")


def main():
    f=load()
    wire=(SIM/SMOKE/"1_310_0/frames.wire").read_bytes()
    scoring(f)
    with tempfile.TemporaryDirectory(dir=SIM) as tmp:
        frames=station(wire,f,Path(tmp))
        test,result=geometry(f,frames,Path(tmp))
    race(test,result)
    surface(f,test)
    ui(f,test,result,SIM/"osc9_preview.png" if "--preview" in sys.argv else None)
    print("PASS OSC9 workstation, no camera, no dataset, no performance claim")


if __name__=="__main__":main()
