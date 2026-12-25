"""Paired development comparison, explicitly separate from both frozen sets."""
import contest_v61 as base
import json
from collections import Counter
from metrology_v6 import measure_box_v6
from metrology_v7 import measure_box_v7
from metrology_v71 import measure_box_v71
from scene_generator_v7 import render_blind_pair

def inputs():
    for z in (1000,2000,3000):
        for tag,seed,yaw,light,dims,dy,dcx in base.c6.DEV_MINI_SPECS:
            l,r,_,cal=base.c6.generate_case(z,1280,720,seed,yaw,light,dims,subpix_dy=dy,d_cx=dcx)
            yield tag,z,l,r,cal,dims
    for tilt in (16.7,23.5):
        for contrast in (.15,1.):
            z=500
            dims=(125,45,80)
            l,r,_,cx,cy=render_blind_pair(z,dims,28.,fx=620.,baseline_mm=30.397,w=640,h=480,
                                         texture_seed=90107,sensor_noise_seed=45178,
                                         pitch_deg=tilt,contrast=contrast,wall_fraction=.25)
            yield f"wall_{tilt}_{contrast}",z,l,r,dict(fx=620.,fy=620.,cx=cx,cy=cy,baseline_mm=30.397,d_cx=0.),dims

def compare(l,r,cal):
    st=base.sv6.run_stereo_v6(l,r,dmax=96,frac=6,strict_mask=True,strict_c63=True,use_zncc=True)
    q=st["ref_q"]
    return {
        "joint_H":measure_box_v6(l,r,q,**cal,mode="joint_H"),
        "support_only":measure_box_v7(l,r,q,**cal,conf_u8=st["ref_conf"],refine=False),
        "hull":measure_box_v71(l,r,q,**cal,conf_u8=st["ref_conf"]),
        "geometric":measure_box_v7(l,r,q,**cal,conf_u8=st["ref_conf"]),
    }

if __name__=="__main__":
    count=Counter()
    for tag,z,l,r,cal,dims in inputs():
        preds=compare(l,r,cal)
        row=dict(tag=tag,z=z)
        for k,v in preds.items():
            sc=base.c6.score_prediction(v,dims,z)
            row[k]=dict(passed=int(sc["pass"]),reason=sc["reason"],
                        errors=sc["signed_pct"].tolist() if v["valid"] else None,
                        fit=v.get("fit",{}).get("accepted"))
            count[k]+=sc["pass"]
        print(json.dumps(row),flush=True)
    print(json.dumps(dict(summary=count)),flush=True)
