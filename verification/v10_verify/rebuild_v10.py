"""Start at raw camera samples; independently verify cached development scores.

One observation at a time. No labels, masks, ranges, target extents or
distance categories are used by the estimator.
"""
import sys,json,time,hashlib
from train_io import ROOT,SIM,Path,np,require,store,get,stamp,sha
from stereo_material import inputs
from refit_trial import pin
from position_refit_v10 import review
from sampled_mesh_v10 import reconstruct,mesh,encode,fallback
from mesh_quality_v10 import layers
from contest_record_v9 import dump
from raw_surface_v9 import NMIN

def hashes(tag):
    code=[Path(__file__),ROOT/"software/host_pc/mesh_quality_v10.py",ROOT/"software/host_pc/sampled_mesh_v10.py",
          ROOT/"software/host_pc/contest_mesh_v9.py",ROOT/"software/host_pc/contest_record_v9.py",
          ROOT/"verification/v10_verify/stereo_material.py",SIM/f"refit_{tag}_a.json"]
    return {**pin(tag),**{p.name:sha(p) for p in code}}

def compare(a,b,name=""):
    if isinstance(a,dict):
        if not isinstance(b,dict) or a.keys()!=b.keys():return name+".keys"
        for k in a:
            err=compare(a[k],b[k],name+"."+k)
            if err:return err
    elif isinstance(a,list):
        if not isinstance(b,list) or len(a)!=len(b):return name+".size"
        for i,(x,y) in enumerate(zip(a,b)):
            err=compare(x,y,name+"."+str(i))
            if err:return err
    elif isinstance(a,float):
        if not isinstance(b,(float,int)) or not np.isclose(a,b,rtol=1.e-8,atol=1.e-6):return name
    elif a!=b:return name
    return ""

def projection(pos,rec):
    name=pos["source"]
    if name not in ("observed","outline"):return None
    t=rec["options"][name]
    seed=t["seed"]
    return dict(table=seed["table"],sigma=seed["sigma"],pose=t["poses"][pos["selected"]])

def evaluate(samples,cam):
    before=time.perf_counter()
    p,h,t=review(*samples,cam)
    ms=(time.perf_counter()-before)*1000.
    v,w,_=reconstruct(samples,cam,p,t)
    old=fallback(samples,t["location"],cam)
    if w is None:require(np.array_equal(v,old),"non-geometric observations changed")
    masks=layers(v,p,t)
    bit=masks["strict"] if w is not None else np.zeros(len(v),bool)
    if bit.sum()<NMIN:bit=np.zeros(len(v),bool)
    ids=mesh(v[bit],samples[0].shape,cam)
    if w is not None:
        require(np.allclose(w@v["xyz"].astype(float),p["position"]["xyz_mm"],atol=1.e-5,rtol=8.e-8),
                "not a measured centroid")
    record=json.loads(dump(dict(position=p,shape=h,model=projection(p,t),vertices=len(v),
               strict=int(bit.sum()),faces=len(ids),ply=hashlib.sha256(encode(v[bit],ids)).hexdigest())))
    arrays=dict(v=v,w=np.empty(0) if w is None else w,strict=bit,ids=ids,old=old)
    return record,arrays,dict(algorithm_ms=ms,total_ms=(time.perf_counter()-before)*1000.)

def run(tag):
    folder=SIM/f"geometry_{tag}_{stamp()}"
    folder.mkdir()
    print(folder,flush=True)
    frozen=hashes(tag)
    ref=get(SIM/f"refit_{tag}_a.json")
    require(ref["sources"]==pin(tag) and ref["train_only"] and not ref["physical"],"uncertified reference")
    prior=get(SIM/f"policy_{tag}_a.json")["data"]
    data={}
    errors=[]
    start=time.perf_counter()
    for k,identity,samples,cam in inputs(tag):
        record,arrays,runtime=evaluate(samples,cam)
        pos,shape=record["position"],record["shape"]
        expected=prior[k]
        if shape["state"]=="v9_retained":
            shape=dict(shape,station={"dimensions_mm":shape["station"]["dimensions_mm"]})
            expected=dict(expected,station={"dimensions_mm":expected["station"]["dimensions_mm"]})
        for what,a,b in (("position",pos,ref["data"][k]),("shape",shape,expected)):
            err=compare(a,b,what)
            if err:
                print("different",k,err,flush=True)
                errors.append([k,err])
        p=folder/f"pair_{len(data):04}.npz"
        with p.open("xb") as f:np.savez(f,**arrays)
        row=dict(raw=identity,geometry=record,cam=cam,shape=samples[0].shape,points=p.name,points_sha=sha(p),**runtime)
        data[k]=row
        if len(data)%10==0:print(tag,len(data),round(time.perf_counter()-start,2),len(errors),flush=True)
    require(frozen==hashes(tag) and set(ref["data"])==set(data) and len(data)==(572 if tag=="vga" else 160),
            "missing rows")
    values=[r["algorithm_ms"] for r in data.values()]
    report=dict(train_only=True,physical=False,tag=tag,sources=frozen,errors=errors,data=data,
                runtime_s=time.perf_counter()-start,ms=np.percentile(values,[50,90,99]).tolist())
    print(store(folder/"index.json",report),report["ms"],flush=True)
    require(not errors,"different from cached trial")

if __name__=="__main__":
    for tag in sys.argv[1:]:
        require(tag in ("vga","matrix"),"invalid development mode")
        run(tag)

