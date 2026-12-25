"""Frozen TRAIN raster into the station solver. No camera, no socket, no test or field data."""
from test_contest_station import np,cv2,SimpleNamespace,Profile,need_error,box_evidence,sample_id,bound_model
from compare_runtime_fit import inputs,manifests
from contest_measure_v9 import measure,sensor_input,POLICY
from contest_decision_v9 import verify
from contest_view_v9 import refocus
from contest_record_v9 import dump
from udp_contest_v9 import reliable,DTYPE
from pathlib import Path
from copy import deepcopy
import json,zlib
from unittest.mock import patch


def scene():
    item=manifests()["near_vga"][1][11]
    l,r,q,c=inputs("near_vga",11,item)
    raw=np.zeros(l.shape,dtype=DTYPE)
    raw["left"],raw["right"],raw["disp_q"],raw["conf"]=l,r,q,c
    data=raw.tobytes()
    pixels=np.frombuffer(data,dtype=DTYPE).reshape(l.shape)
    p=Profile(640,480,int(item["sha256"][:8],16),1,False)
    lock=SimpleNamespace(cam=item["cam"],profile=p,check=lambda:None)
    f=dict(frame_id=11,width=640,height=480,calib_id=p.calib_id,cfg_epoch=p.epoch,generation=0,
           dline=0,flags=p.flags|1,frac=6,seconds=1.,crc32=zlib.crc32(data),
           certificate=dict(tick=0,dt_cyc=0,line_l=1800,line_r=1800),**{k:pixels[k] for k in DTYPE.names})
    return f,lock


def run():
    f,lock=scene()
    need_error(lambda:measure([f],None),"uncalibrated")
    need_error(lambda:measure([f],lock,numeric="analytic"),"offline_only_kernel")
    for k,val,why in (("flags",0,"wrong_profile"),("calib_id",0,"wrong_profile"),("cfg_epoch",0,"wrong_profile"),
                     ("dline",-2,"out_of_sync"),("left",f["left"][1:],"wrong_raster"),("disp_q",f["conf"],"wrong_raster")):
        need_error(lambda:measure([{**f,k:val}],lock),why)
    for key,x in (("dt_cyc",1801),("line_l",0),("line_r",1805)):
        p=dict(f,certificate={**f["certificate"],key:x})
        need_error(lambda:measure([p],lock),"out_of_sync")
    v=measure([f],lock)
    assert "dimensions_mm" in v,v
    assert bound_model(f,v) and v["policy"]==POLICY
    raw=json.loads(dump(v))
    def check(o,cam=lock.cam):box_evidence(o,{sample_id(f):f},POLICY,cam)
    check(raw)
    bad=deepcopy(raw)
    bad["quality"]["envelope"]["stress_pct"][0]=0.
    need_error(lambda:check(bad),"unsafe_geometry")
    need_error(lambda:check(raw,dict(lock.cam,fx=10.)),"precision_camera")
    need_error(lambda:check(dict(raw,policy="old")),"measurement_policy")
    bad=deepcopy(raw)
    del bad["quality"]
    need_error(lambda:check(bad),"missing_geometry_proof")
    for key,x in (("initial_sigma_pct",[np.nan]*4),("refit_sigma_pct",[0]*4),("tilt_deg",1.6),
                  ("desk_sigma_px",0.),("vertical_px",.5),("coverage",0.49),("regions",5),
                  ("min_gain",0),("roof",19),("support",.60)):
        q=deepcopy(raw["quality"])
        q["inputs"][key]=x
        try:verify(q,raw["dimensions_mm"],lock.cam)
        except ValueError:continue
        raise AssertionError(key)
    fs=[dict(f,frame_id=(0xfffffffc+j)&0xffffffff,seconds=1+j/30,
             certificate=dict(f["certificate"],tick=(900000*(j-3))&0xffffffffffffffff)) for j in range(8)]
    need_error(lambda:measure(fs[:-1],lock),"burst_length")
    need_error(lambda:measure(fs[:-1]+[fs[-2]],lock),"frame_gap")
    need_error(lambda:measure(fs[:-1]+[dict(fs[-1],generation=1)],lock),"frame_gap")
    # A missing final observation or a filled sample is never recovered from the seven earlier frames.
    conf=f["conf"].copy()
    y,x=np.nonzero(reliable(f["disp_q"],conf))
    sel=(y[:50],x[:50])
    conf[sel]|=16
    left,right,q,c,motion=sensor_input(fs[:-1]+[dict(fs[-1],conf=conf)])
    assert (q[sel]==65535).all() and (c[sel]==0).all() and np.count_nonzero(q!=65535)==len(y)-50
    assert np.array_equal(left,f["left"]) and np.array_equal(right,f["right"])
    shifted=dict(fs[-1],left=np.roll(f["left"],9,1))
    with patch("contest_measure_v9.solve",side_effect=AssertionError("moving burst entered fit")):
        out=measure(fs[:-1]+[shifted],lock)
        assert out["reason"] in ("global_motion","local_motion") and "dimensions_mm" not in out
    rejected=measure([dict(f,conf=np.zeros_like(f["conf"]))],lock)
    assert "reason" in rejected and "dimensions_mm" not in rejected
    check(rejected)
    need_error(lambda:check(dict(rejected,volume_cm3=1.)),"solver_reject")
    for why in ("joint_sensitivity","unreliable_desk","global_motion","raw_depth"):
        assert why!=refocus(why)
    print("PASS live policy / raw Q6 / burst wrap, stale, holes, camera and proof tampering",v["dimensions_mm"],
          "conditional stress",v["quality"]["envelope"]["stress_pct"])


if __name__=="__main__":
    cv2.setNumThreads(1)
    run()
