"""Offline optical replay, no transport, calibration writing or live capture."""
from pathlib import Path
import json
import cv2
import numpy as np
from stereo_v6_golden import run_stereo_v6


def replay(folder,cal,shape):
    W,H=shape
    P,Q=(np.asarray(cal[k],float) for k in ("P1","P2"))
    B=-Q[0,3]/Q[0,0]
    if not 27.5<=B<=33 or abs(B-cal["baseline_mm"])>.1:
        raise ValueError("baseline or eye order")
    cams=dict(fx=P[0,0],fy=P[1,1],cx=P[0,2],cy=P[1,2],baseline_mm=B,d_cx=P[0,2]-Q[0,2])
    images,masks=[],[]
    for n,eye in enumerate("LR",1):
        mats=[np.asarray(cal[s+str(n)],float) for s in "KDRP"]
        x,y=cv2.initUndistortRectifyMap(*mats,(W,H),cv2.CV_32FC1)
        frames=[cv2.imread(str(folder/f"{eye}_{i:02d}.png"),0) for i in range(8)]
        if any(a is None or a.shape!=(H,W) for a in frames):raise ValueError("missing frame or wrong size")
        avg=np.rint(np.mean(frames,axis=0)).astype(np.uint8)
        images.append(cv2.remap(avg,x,y,cv2.INTER_LINEAR))
        masks.append((x>=0)&(x<=W-1)&(y>=0)&(y<=H-1))
    st=run_stereo_v6(*images,dmax=32 if W==160 else 96,ok_l=masks[0],ok_r=masks[1])
    return (*images,st["ref_q"],dict(**cams,conf_u8=st["ref_conf"]))


def cases(root,held):
    kit=root/"verification/teammate_field_kit"
    history=root/"verification/board_test_kit/results"
    tasks=[]
    if held:
        for key in ("231725","232744","233052","234313","233701"):
            folder,=(history/"04_real_boxes").glob("*_"+key)
            tasks.append(("crop" if key=="233701" else "history",folder,history/"03_calib_pairs/calib_real.json"))
    split="blind_eval" if held else "dev_tune"
    report=(kit/"CAPTURE_AUDIT_REPORT.md").read_text(encoding="utf-8-sig")
    for p in sorted((kit/"captures").glob("boxes_*/*/meta.json")):
        # Field kit naming includes the split; never inspect blind metadata during dev.
        if not held and not p.parent.name.startswith("box_dev_tune_"):continue
        m=json.loads(p.read_text(encoding="utf-8-sig"))
        if m["split"] not in ([split,"empty_ref"] if held else [split]):continue
        if not any(p.parent.parent.name in line and "完整" in line for line in report.splitlines()):
            raise ValueError("refresh kit integrity report first")
        c,=(kit/"captures").glob("calib_*/calib_%dx%d.json"%(m["width"],m["height"]))
        if not any(c.parent.name in line and "**PASS**" in line for line in report.splitlines()) or ("[异常] "+chr(96)+p.parent.name+chr(96)) in report:raise ValueError("no approved calibration")
        tasks.append((m["split"],p.parent,c))
    for pool,folder,file in tasks:
        cal=json.loads(file.read_text(encoding="utf-8-sig"))
        m=json.loads((folder/"meta.json").read_text(encoding="utf-8-sig"))
        W,H=cal.get("image_size",cal.get("image_size_captured"))
        gate=.25 if W<=200 else .35 if W<=700 else .45
        if cal.get("verdict","PASS")!="PASS" or cal["valid_pairs"]<15 or cal["rms_stereo_px"]>gate:
            raise ValueError("bad calibration")
        if (m["crc_errors"] or m["n_frames"]!=8 or m.get("motion_diff",0)>2.5
            or (m.get("width",W),m.get("height",H))!=(W,H)):
            raise ValueError("invalid capture")
        meta=dict(resolution=f"{W}x{H}",distance=m.get("dist_true_mm"),light=m.get("light"),
                  material=m.get("surface_type"),ae_locked=m.get("ae_locked_all"),skew_ms=m.get("skew_ms_median"))
        if pool not in ("crop","empty_ref"):
            L,W0,h=[float(m["ruler_gt_mm"][k]) for k in "LWH"]
            if min(L,W0,h)<=5:raise ValueError("missing GT")
            meta["gt"]=[max(L,W0),min(L,W0),h]
        yield pool,folder.name,replay(folder,cal,(W,H)),meta
