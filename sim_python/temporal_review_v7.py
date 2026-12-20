"""Paired B4 ablation. All records are diagnostics, never live measurements."""
import contest_v61 as b
from review_v7 import recorded,root
from temporal_v7 import static_pair,fuse_depth,measurement_gate
from metrology_v7 import measure_box_v7
import cv2
import numpy as np
import json

def match(pair):
    return b.sv6.run_stereo_v6(*pair,dmax=32,frac=6,strict_mask=True,strict_c63=True,use_zncc=True)["ref_q"]

def record(name,method,pair,disp,cal,truth):
    pred=measure_box_v7(*pair,disp,**cal)
    live=measurement_gate(pred,disp.shape)
    err={k:round(100*(pred[k+"_mm"]/truth[k]-1),2) for k in "LWH"} if pred["valid"] else None
    print(json.dumps(dict(name=name,method=method,error_pct=err,
                          reason=pred.get("reject_reason"),production=live)),flush=True)

if __name__=="__main__":
    c=json.loads((root/"03_calib_pairs/calib_real.json").read_text())
    maps=[cv2.initUndistortRectifyMap(*[np.array(c[k+i]) for k in ("K","D","R","P")],
                                     (160,120),cv2.CV_32FC1) for i in ("1","2")]
    for tag,mean,cal,_,truth in recorded():
        fs=[[cv2.remap(cv2.imread(str(root/"04_real_boxes"/tag/f"{eye}_{i:02}.png"),0),
                       *mp,cv2.INTER_LINEAR) for eye,mp in zip("LR",maps)] for i in range(8)]
        record(tag,"single",fs[-1],match(fs[-1]),cal,truth)
        record(tag,"mean8",mean,match(mean),cal,truth)
        try:
            pair,quality=static_pair(fs)
        except ValueError as exc:
            print(json.dumps(dict(name=tag,method="pre_and_post_veto",reason=str(exc))),flush=True)
            continue
        record(tag,"before_match",pair,match(pair),cal,truth)
        record(tag,"after_match",pair,fuse_depth(fs,[match(f) for f in fs]),cal,truth)
