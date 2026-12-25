"""Recorded B4 plane diagnostics only. Not object measurements or ground truth."""
import argparse
import json
from pathlib import Path
import contest_v61 as bench
from review_v7 import recorded
import metrology_v6 as v6
import numpy as np
from plane_model_v7 import rays_for,select_support_plane


def inspect_pair(q,c,cal):
    fb=cal["fx"]*cal["baseline_mm"]
    d,valid,_,weights=v6.canonicalize_pair(q,6,cal["d_cx"],c,True)
    valid &= (d>fb/4500)&(d<fb/120)&((c&16)==0)
    rays=rays_for(d.shape,cal["fx"],cal["fy"],cal["cx"],cal["cy"])
    plane=select_support_plane(rays,d,valid,weights,fb)
    residual=d-plane["desk"]
    height=plane["d"]*residual/np.maximum(d,.25)
    fg=valid&(plane["desk"]>.25)&(height>6.)&(residual>3.5*plane["sigma"])
    return dict(pitch_deg=float(np.rad2deg(np.arcsin(-plane["n"][2]))),
        desk_support=int(plane["mask"].sum()),noise_px=plane["noise"],
        candidate_count=int(fg.sum()),h_p85_mm=float(np.percentile(height[fg],85)) if fg.any() else None)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--cache",type=Path)
    args=p.parse_args()
    for name,imgs,cal,d,_ in recorded():
        if args.cache:
            with np.load(args.cache/(name+".npz")) as v:
                q,c=v["q"],v["c"]
        else:
            result=bench.sv6.run_stereo_v6(*imgs,dmax=d,frac=6,strict_mask=True,
                                          strict_c63=True,use_zncc=True)
            q,c=result["ref_q"],result["ref_conf"]
        try:
            diag=inspect_pair(q,c,cal)
        except ValueError as exc:
            diag=dict(error=str(exc))
        print(json.dumps(dict(source=name,measurement_valid=False,**diag)),flush=True)
