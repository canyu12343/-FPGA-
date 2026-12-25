"""Replay recorded pairs and previously disclosed development examples, never live mode."""
import contest_v61 as bench
import numpy as np
import cv2
import json
import csv
import sys
from pathlib import Path
from metrology_v71 import measure_box_v71

root = Path(__file__).resolve().parents[2]/"verification/board_test_kit/results"


def recorded():
    cal=json.loads((root/"03_calib_pairs/calib_real.json").read_text())
    intr=dict(fx=cal["fx_160"],fy=cal["fy_160"],cx=cal["cx_160"],cy=cal["cy_160"],
              baseline_mm=cal["baseline_mm"],d_cx=cal["d_cx_160"])
    maps=[cv2.initUndistortRectifyMap(*[np.array(cal[k+i]) for k in ("K","D","R","P")],
                                     (160,120),cv2.CV_32FC1) for i in ("1","2")]
    for folder in sorted((root/"04_real_boxes").glob("case*")):
        pair=[cv2.remap(cv2.imread(str(folder/(side+"_mean8.png")),0),*mp,cv2.INTER_LINEAR)
              for side,mp in zip("LR",maps)]
        meta=json.loads((folder/"meta.json").read_text())
        yield folder.name,pair,intr,32,meta["ruler_gt_mm"]


def disclosed():
    for path,seed in (("A4*/*joint_H*scenes.csv",140954),("A5*/calib*joint_H*scenes.csv",473739)):
        with next(root.glob(path)).open() as f:
            r=next(row for row in csv.DictReader(f) if int(row["seed"])==seed)
        dims=[float(r["gt_"+k]) for k in "LWH"]
        l,r,_,cal=bench.c6.generate_case(int(r["dist_mm"]),1280,720,seed,float(r["yaw_deg"]),
            r["light"],dims,float(r["dy_true"]),float(r["d_cx"]))
        yield str(seed)+"_rounded_csv_reconstruction",(l,r),cal,96,dict(zip("LWH",dims))


if __name__=="__main__":
    for group in ([recorded] if "--recorded" in sys.argv else [recorded,disclosed]):
        for tag,imgs,cal,D,truth in group():
            # Keep thumbnail inference and error analysis in review_v7.py.
            # The 7.1 production gate runs before any geometry.
            st=bench.sv6.run_stereo_v6(*imgs,dmax=D,frac=6,strict_mask=True,strict_c63=True,use_zncc=True)
            res=measure_box_v71(*imgs,st["ref_q"],conf_u8=st["ref_conf"],**cal)
            print(json.dumps(dict(source=tag,truth=truth,pred=res)),flush=True)

