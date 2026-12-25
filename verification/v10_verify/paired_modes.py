"""Controlled development stress. Both VGA and 720p, same TRAIN split.

Only left/right/FPGA-compatible Q6/confidence and active camera intrinsics
cross the estimator boundary. Analytic disparities are never opened.
"""
from train_io import (ROOT,Path,SIM,stamp,sha,store,get,np,cv2,require,dump)
from train_proposals import roster,PACK,DESIGN,INPUTS
from cuboid_review_v10 import review
from desk_band_v10 import align,FAIL
from sampled_mesh_v10 import reconstruct
from mesh_quality_v10 import layers
from contest_record_v9 import dump as serialize
from time import perf_counter
import json

def pin():
    names=[Path(__file__),ROOT/"verification/v9_verify/train_proposals.py"]+[
          ROOT/"software/host_pc"/f"{name}.py" for name in ("desk_registration_v9","area_center_v9",
              "metrology_v9","distributed_desk_v9","binocular_meter_v9","surface_compete_v9",
              "desk_band_v10","cuboid_review_v10","position_fit_v10","silhouette_seed_v10",
              "edge_profile_v10","local_radiance_v10","pose_start_v10","sampled_mesh_v10",
              "relief_pair_v10","stereo_location_v10","mesh_quality_v10","support_phase_v10")]
    return dict(design=DESIGN,inputs=INPUTS,**{p.name:sha(p) for p in names})

def pairs():
    for item in roster():
        f=PACK/item["file"]
        require(f.parent==PACK and sha(f)==item["sha256"],"changed pixels")
        with np.load(f,allow_pickle=False) as pack:
            arr=tuple(pack[k] for k in ("left","right","q","conf"))
        for a in arr:a.flags.writeable=False
        yield f.name,item["sha256"],arr,item["cam"]

def estimate(pixels,cam):
    p,s,rec=review(*pixels,cam)
    seed=rec["current"]
    loc=dict(rec["location"])
    loc.pop("ms",None)
    v,w,orig=reconstruct(pixels,cam,p,rec)
    masks=layers(v,p,rec)
    result=dict(position=p,shape=s,old=loc,count=len(v),strict=int(masks["strict"].sum()) if w is not None else 0)
    if seed.get("valid"):result["initial"]=[seed[n] for n in ("L_mm","W_mm","H_mm")]
    if w is not None:
        item=rec["options"][p["source"]]["seed"]
        try:
            alt=align(pixels[:2],*pixels[2:],item)
            result.update(support=alt["desk"],table=alt["table"],base=item["table"])
        except FAIL as e:result["reason"]=str(e)
    return json.loads(serialize(result))

def trial():
    entries={}
    sources=pin()
    start=perf_counter()
    for name,fingerprint,images,cam in pairs():
        rows=estimate(images,cam)
        require(name not in entries,"duplicate")
        entries[name]=dict(sha=fingerprint,result=rows,shape=images[0].shape)
        if len(entries)%10==0:print(len(entries),round(perf_counter()-start,1),flush=True)
    require(pin()==sources and len(entries)==160,"changed run")
    return dict(sources=sources,train_only=True,physical=False,entries=entries)
if __name__=="__main__":
    print(store(SIM/"modes_a.json",trial(),True))
