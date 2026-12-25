"""Scoring process only. Never imported by an estimator or by the capture tools."""
from dev_pixels import (np, get, store, require, WORK, SIM, OUT, sha, ROOT, INDEX, INPUT_SHA, RTL,
                        HD_LOG, HD_INDEX, Path, dump, hashlib)
from train_io import META, META_SHA
REF=WORK/"dev_reference.json"
LEVELS={500:1.,1000:1.5,2000:2.,3000:3.}

def entry(group,i,key,z,cam,scene,label):
    rec=dict(group=group,i=i,identity=key,z=z,has=scene is not None,label=list(label))
    if scene is None:return rec
    m,ray=scene
    c=m["cam"]
    A=np.asarray(m["dims"],float)
    center=np.asarray(m["center"],float)
    require(min(A)>0 and center[2]==z,"bad truth")
    # Apparent height along the table normal. Only an evaluation stratifier,
    # never an observation or a condition for selecting a method.
    extent=float(c['fy']*A[2]*np.cos(np.deg2rad(m["tilt"]))/center[2])
    d0=c["fx"]*c["baseline_mm"]/center[2]
    rec.update(dims=A.tolist(),center=center.tolist(),true_B=c["baseline_mm"],
        visible=ray[3].tolist(),bb=ray[4].tolist(),pitch=float(m["tilt"]),depth_signal=d0,
        approx_h_px=extent,nominal=(cam==c))
    return rec

def make():
    from sample_support import scene,controls
    # Same camera frame as score_modes.ground without importing other experiments.
    def ground(t):
        c=t["cam"]
        ctr=t["z"]*np.array([t["du"]/c["fx"],t["dv"]/c["fy"],1.])
        return dict(t,center=ctr.tolist(),tilt=t["pitch"],roll=0.)
    from train_proposals import DESIGN,PACK
    from camera_eval import reference
    require(sha(INDEX)==INPUT_SHA and sha(META)==META_SHA and sha(RTL/"index.json")==HD_INDEX,"changed inputs")
    env=controls()
    M=get(META)
    inputs=get(INDEX)
    pairs=get(RTL/"index.json")["rows"]
    hd=OUT/(RTL.name+".json")
    require(sha(hd)==HD_LOG and sha(PACK/"design.json")==DESIGN,"bad RTL source or design")
    hashes=get(hd)["samples"]
    objs=[]
    for i in range(572):
        item=M[str(i)]
        z,o=scene(item,env)
        x=inputs[str(i)]
        objs.append(entry("vga",i,x["raw"],int(z),x["cal"],o,item["key"]))
    layout=get(PACK/"design.json")["training"]
    for i in range(82):
        el=pairs[i]
        h=hashes[i]["sha"]
        if i>=80:
            objs.append(entry("rtl",i,h,0,{},None,["control","uniform",el["value"]]))
            continue
        g,num=el["key"].removesuffix(".npz").split("_")
        m=ground(layout[int(num)])
        require(el["cam"]==m["cam"] and g in ("carton","white") and m["z"] in (2000,3000),"wrong camera")
        objs.append(entry("rtl",i,h,int(m["z"]),el["cam"],(m,reference(m)),["rtl",g,int(num)]))
    require(len(objs)==654 and sum(x["has"] for x in objs)==491,"population changed")
    result=dict(rows=objs,train_only=True,physical=False,source=sha(Path(__file__)),inputs=[INPUT_SHA,META_SHA,HD_INDEX,HD_LOG,DESIGN])
    print("reference",store(REF,result,True))

def read():
    a=get(REF)
    require(a["source"]==sha(Path(__file__)) and a["inputs"][:4]==[INPUT_SHA,META_SHA,HD_INDEX,HD_LOG]
            and a["train_only"] and not a["physical"] and len(a["rows"])==654,"unbound reference")
    return a["rows"]
if __name__=="__main__":make()
