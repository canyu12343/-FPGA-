"""Temporary fixtures only. No real holdout data is opened or generated."""
import contextlib
import io
import json
import tempfile
from pathlib import Path
from unittest.mock import patch
import field_batch as fb
import teammate_calib_capture as cal
import numpy as np
import cv2


def fails(f,token):
    try:f()
    except ValueError as exc:
        if token not in str(exc):raise
    else:raise AssertionError("allowed "+token)


def fake_case(root,split,gray):
    p=root/"boxes_640x480"/(fb.PREFIX[split]+"fixture")
    p.mkdir(parents=True)
    meta=dict(scene_kind="box" if split!="empty_ref" else "empty_table",split=split,
              source_mode="dir",width=640,height=480,n_frames=8,crc_errors=0,motion_diff=0.,
              ruler_gt_mm={"L":100.,"W":90.,"H":80.},dist_true_mm=1000.,distance_measured=True)
    fb.save(p/"meta.json",meta)
    images=[]
    for i,k in enumerate("LR"):
        image=np.full((480,640),gray+i,np.uint8)
        images.append(image)
        for j in (*range(8),"mean8"):
            suffix=j if isinstance(j,str) else f"{j:02}"
            assert cv2.imwrite(str(p/f"{k}_{suffix}.png"),image)
    assert cv2.imwrite(str(p/"preview_sidebyside.png"),np.hstack(images))
    return p


def exercise(raw,out):
    cdir=raw/"calib_640x480_temp"
    cdir.mkdir(parents=True)
    cal._test_in(cdir)
    good=fb.read(cdir/"calib_640x480.json")
    assert fb.audit.calibration_ok(good,cdir)
    bad=fb.read(cdir/"calib_640x480.json")
    bad["P2"][0][3]*=-1
    assert not fb.audit.calibration_ok(bad,cdir)
    assert not fb.audit.calibration_ok(dict(good,used_pairs=["pair_00_L.png"]*20),cdir)
    marker=cdir/(good["used_pairs"][0][:-6]+".excluded")
    marker.touch()
    assert not fb.audit.calibration_ok(good,cdir)
    marker.rename(cdir/"previous_marker.txt")
    dev=fake_case(raw,"dev_tune",70)
    fake_case(raw,"empty_ref",120)
    hidden=fake_case(raw,"blind_eval",130)
    meta=hidden/"meta.json"
    clean=meta.read_bytes()
    meta.write_bytes(b"forbidden in dev")
    with patch.object(fb,"replay",return_value=("L","R","D",{"fx":12.})) as rep, \
         patch.object(fb,"desk",return_value=dict(pitch_deg=23.)), \
         patch.object(fb.joint,"measure_box_v6",return_value=dict(valid=False,reject_reason="no_surface")), \
         patch.object(fb.experimental,"measure_box_v9",return_value=dict(valid=True,L_mm=104.,W_mm=90.,H_mm=80.,
                    volume_mm3=748800.,plane_n=[0,-1,0],publishable=np.bool_(True))) as trial, \
         patch.object(fb.live,"measure_box_v7",return_value=dict(valid=True,L_mm=100.,W_mm=90.,H_mm=80.,
                    volume_mm3=720000.,plane_n=[0,-1,0],publishable=False)) as est:
        fb.execute("dev","dev")
        assert rep.call_count==2 and est.call_count==1
        assert est.call_args.kwargs=={"fx":12.} and est.call_args.args==("L","R","D")
        assert trial.call_args==est.call_args and trial.call_count==1
        assert "blind_eval" not in str(fb.read(out/"dev"/"manifest.json"))
        meta.write_bytes(clean)
        fb.execute("freeze","held","dev")
        meta.write_bytes(clean+b" ")
        fails(lambda:fb.execute("score","held"),"changed")
        assert rep.call_count==2
        meta.write_bytes(clean)
        fb.execute("score","held")
        assert rep.call_count==3 and est.call_count==2
        scores=fb.read(out/"held"/"summary.json")
        assert scores["joint_H/1m"]["n"]==1 and scores["joint_H/1m"]["numeric"]==0
        assert scores["v7/1m"]["raw_pass"]==1 and scores["v7/1m"]["gated_pass"]==0
        assert scores["v7/1m"]["released"]==0 and scores["v7/1m"]["false_release"]==0
        assert trial.call_count==2 and trial.call_args==est.call_args
        assert scores["v9/1m"]["raw_pass"]==0 and scores["v9/1m"]["false_release"]==1
        assert scores["v9/1m"]["released"]==1 and scores["v9/1m"]["release_pct"]==100
        assert scores["v9/2m"]["n"]==0 and scores["v9/2m"]["release_pct"] is None
        fails(lambda:fb.execute("score","held"),"already started")
        hidden=hidden.rename(hidden.with_name("box_blind_eval_renamed"))
        for f in hidden.glob("*_0?.png"):
            assert cv2.imwrite(str(f),cv2.imread(str(f),0),[cv2.IMWRITE_PNG_COMPRESSION,9])
        fb.execute("freeze","renamed","dev")
        fails(lambda:fb.execute("score","renamed"),"already consumed")
        for f in dev.glob("*.png"):(hidden/f.name).write_bytes(f.read_bytes())
        fb.execute("freeze","copied","dev")
        fails(lambda:fb.execute("score","copied"),"same pair")
        assert rep.call_count==3
    assert fb.tier(350)==fb.tier(500) and fb.tier(2700)=="3m" and fb.tier(700)=="off_target"


if __name__=="__main__":
    with tempfile.TemporaryDirectory(prefix="field_batch_mock_") as folder:
        base=Path(folder)
        with patch.object(fb,"RAW",base/"raw"),patch.object(fb,"OUT",base/"results"),contextlib.redirect_stdout(io.StringIO()):
            exercise(fb.RAW,fb.OUT)
    print("PASS temporary fixture: calibration sign, exclusions, dev isolation, score-only truth, hash change, single use, overlap")

