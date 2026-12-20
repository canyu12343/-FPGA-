"""End-to-end receive test with real Verilator GMII bytes, including electrical-fault models.
Never opens the network. CID and camera constants here belong to the synthetic fixture only.
"""
from check_contest_stream import packets,SIM
from live_fixtures import CID
from station_release import verified_live
from contest_geometry_v9 import at_pixel,measured_points
from contest_view_v9 import Dashboard,PointView
from udp_contest_v9 import Profile,Decoder,SOURCE
from workstation_depth_v9 import np,cv2
import sys

SNAPSHOT="live_sim_20261220_175212_115"
CAM=dict(fx=586.,fy=586.,cx=320.,cy=240.,d_cx=0.,baseline_mm=30.4)


def case(folder,name,calib):
    main=Decoder(Profile(calib_id=calib))
    wrong=Decoder(Profile(calib_id=0 if calib else CID))
    data=(folder/name/"frames.wire").read_bytes()
    records=[]
    if name in ("unplug","skew"):
        assert not data
        return [],0
    for i,p in enumerate(packets(data)):
        # A monotonic test clock exercises framing only. No timing or capture FPS claim.
        now=1+i*.000016
        assert wrong.push(p,SOURCE,now) is None
        f=main.push(p,SOURCE,now)
        if f is None:continue
        records.append(f)
        assert f["raw"]==(folder/name/f"core_{f['frame_id']}.raw").read_bytes()
        cert=f["certificate"]
        assert cert["alert_ms"]<=50 and cert["loc_ok"] and not cert["loc_error"]
        if calib:
            k=f["frame_id"]-1
            assert 0<=k<3 and cert["global_alert"]==k
            # The calibrated branch receives an artificial interior plane, not a real measurement.
            q=(7,29,66)[k]
            point=at_pixel(f,320,240,CAM)
            assert abs(point["d_px"]-q)<=1 and point["x_mm"]==point["y_mm"]==0.
            assert abs(point["z_mm"]*point["d_px"]-586*30.4)<1.e-6
            xyz,_,disp=measured_points(f,CAM)
            assert np.allclose(xyz[:,2]*disp/64,586*30.4,rtol=1.e-6)
        else:
            assert cert["global_alert"]==3 and not cert["found"]
            assert "z_mm" not in at_pixel(f,320,240,None)
    ids=[f["frame_id"] for f in records]
    if name in ("short","unlock"):
        assert ids==[1,3,4] and records[0]["generation"]!=records[1]["generation"]
        assert records[1]["generation"]==records[2]["generation"]
    else:assert ids==[1,2,3] and len({f["generation"] for f in records})==1
    return records,len(data)//1494


def run(preview=False):
    d,report,raw=verified_live(SNAPSHOT)
    complete=count=0
    for group,names,calib in (("identity",("normal","late","short","unlock","unplug","skew"),0),
                              ("synthetic",("remap","remap_late"),CID)):
        for name in names:
            frames,total=case(d/group,name,calib)
            count+=total
            complete+=len(frames)
            if name=="remap" and preview:
                dash=Dashboard(CAM)
                dash.uv=320,240
                m=dash.draw(frames[1],simulation=True,note="仿真标定  /  非实物测量")
                assert cv2.imwrite(str(SIM/"station_rtl_metric.png"),m)
                cloud=PointView()
                m=cloud.draw(frames[1],dash,simulation=True)
                assert cv2.imwrite(str(SIM/"station_rtl_cloud.png"),m)
    assert complete==18 and count==29559
    print("PASS",count,"simulated Ethernet packets,",complete,"complete OSC9 pairs; wrong profile and failed frame vetoed")


if __name__=="__main__":run("--preview" in sys.argv)
