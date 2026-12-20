"""Scoring only. Quantify how far labelled dimensions are from the OBJ extent.

This reads the mesh geometry/annotations, not the estimator. It neither predicts
from labels nor creates a replacement truth. Results cannot update any solver.
"""
import json
import csv
from pathlib import Path
import numpy as np
from freeze import OUT,EXT,verify


def compare(directory=OUT):
    verify()
    dest=directory/"mesh_extent_audit.csv"
    with dest.open("x",encoding="utf-8",newline="") as fp:
        w=csv.writer(fp)
        w.writerow(["split","scene","category","mesh_dy_mm","label_H_mm",
                    "signed_extent_gap_pct","keypoint_span_H_mm","top_bottom_trimmed_dy_mm",
                    "support_tilt_deg","verts","label_footprint_ratio"])
        seen=set()
        for parent in (EXT/"CubeRefine-R-CNN/data",EXT/"parcel3d_sample"):
            for p in sorted(parent.glob("*/*/annotations.json")):
                if p.parent.name in seen:continue
                seen.add(p.parent.name)
                meta=json.loads(p.read_text(encoding="utf8"))["annotations"][0]
                pose=meta["pose"]
                h=1000*pose["dimensions"]["height"]
                pts=np.asarray(pose["keypoints3d"])
                vert=np.array([float(x.split()[2])*1000 for x in (p.parent/"model/model.obj").read_text(
                    encoding="utf8").splitlines() if x.startswith("v ")])
                span=np.ptp(vert)
                ratios=[pose["dimensions"][k] for k in ("length","width")]
                tilt=np.degrees(np.arcsin(abs(meta["rot_mat"][2][1])))
                w.writerow([p.parent.parent.name,p.parent.name,meta["category_id"],span,h,
                            100*(span/h-1),np.ptp(pts[:,1])*1000,np.ptp(np.percentile(vert,[1,99])),
                            tilt,len(vert),max(ratios)/min(ratios)])
    print("extent audit",len(seen))


if __name__=="__main__":compare()

