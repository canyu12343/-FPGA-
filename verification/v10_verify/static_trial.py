"""Single vs pre-averaged exposures on the 160 frozen pose TRAIN records.

No matching or generation. The two sets are paired variants of the same
view, not independent scenes. A new fit is never authorized for display.
"""
from train_io import ROOT, SIM, Path, require, np, get, sha, store, stamp
from guard_trial import signature
from paired_modes import pairs
from guarded_shape_v10 import review
from sampled_mesh_v10 import reconstruct, encode
from mesh_quality_v10 import layers
from mesh_topology_v10 import build
from rebuild_v10 import projection, NMIN
from contest_record_v9 import dump
import json,hashlib,time
BASE=ROOT/".sim_out/v9/pose_burst"
ORIGIN={"carton":"da410cb9d8d9c1c04238558f8ec844e9490ff695d0b04810aa7fbd0e08d569f3",
        "white":"23b94f29b0b6da698b1d72e1433be108a252c4f2c7ca5089368fc50fb86d28b3"}

def dig(b):return hashlib.sha256(b).hexdigest()
def pins():
    files=[Path(__file__),ROOT/"software/host_pc/mesh_topology_v10.py",
           SIM/"guarded_a.json",SIM/"refit_matrix_a.json"]
    return {**signature(),**{p.name:sha(p) for p in files},**ORIGIN}
def approved():
    lookup={}
    for group,h in ORIGIN.items():
        folder=BASE/("mean01_"+group)
        proof=folder/"complete.json"
        src=folder/"sources.json"
        rec=folder/"progress.jsonl"
        require(sha(proof)==h,"unapproved TRAIN run")
        meta=get(proof)
        require(sha(src)==meta["sources"] and sha(rec)==meta["records"] and meta["n"]==80,"source mismatch")
        settings=get(src)
        require(settings["frames"]==8 and settings["mean"]=="round_even" and settings["group"]==group,
                "unknown temporal operation")
        for i,line in enumerate(rec.read_bytes().splitlines()):
            p=json.loads(line)
            f=folder/f"pair_{i:03}.npz"
            require(p["index"]==i and i<80 and len(p["files"])==2 and
                    all(len(a)==len(set(a))==8 for a in p["files"]),"burst quality")
            lookup[f"{group}_{i:03}.npz"]=(p,f)
    require(len(lookup)==160,"expected complete static set")
    return lookup

def source():
    good=approved()
    for name,h,raw,cam in pairs():
        entry,f=good.pop(name)
        require(entry["source"]==h and sha(f)==entry["sha"] and
                all(dig(raw[i].tobytes())==entry["files"][i][0] for i in range(2)),"not the same initial frame")
        with np.load(f,allow_pickle=False) as packed:
            require(set(packed)=={"left","right","q","conf"},"not raw")
            averaged=tuple(packed[k] for k in ("left","right","q","conf"))
        for a in averaged:
            a.flags.writeable=False
            require(a.shape==raw[0].shape,"changed profile")
        yield name,raw,averaged,cam,entry["sha"],h
    require(not good,"incomplete burst bank")

def solve(samples,cam):
    p,s,extra=review(*samples,cam)
    v,w,_=reconstruct(samples,cam,p,extra)
    m=projection(p,extra)
    strict=layers(v,p,extra)["strict"] if w is not None else np.zeros(len(v),bool)
    if strict.sum()<NMIN:strict=np.zeros(len(v),bool)
    ids=build(v[strict],samples[0].shape,m,min_cos=2.**-.5)
    if "station" in s:s=dict(s,station=dict(dimensions_mm=s["station"]["dimensions_mm"]))
    a=extra["current"]
    raw=[a[k] for k in ("L_mm","W_mm","H_mm")] if a.get("valid") else None
    row=dict(location=p,shape=s,initial=raw,points=len(v),strict=int(strict.sum()),triangles=len(ids),
             mesh=dig(encode(v[strict],ids)))
    return json.loads(dump(row))

def run():
    start=pins()
    data={}
    t=time.perf_counter()
    for k,_,arrays,cam,h,initial in source():
        data[k]=dict(source=h,paired=initial,fit=solve(arrays,cam))
        if len(data)%10==0:print(len(data),round(time.perf_counter()-t,2),flush=True)
    require(len(data)==160 and start==pins(),"modified run")
    return dict(data=data,sources=start,train_only=True,physical=False,static=True)

if __name__=="__main__":print(store(SIM/"static_trial_a.json",run(),True))
