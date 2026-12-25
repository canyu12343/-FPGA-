"""Unchanged TRAIN camera observations from existing V9 720p optical caches.

The pre/post data are diagnostic variants of the same static views. No new
matching is performed by the estimator. The post confidence is inherited
from the last exposure. The original burst is not assumed to be hardware.
"""
from train_io import ROOT,SIM,Path,np,get,sha,store,require
from rebuild_v10 import hashes
from position_refit_v10 import review
from sampled_mesh_v10 import reconstruct
from mesh_quality_v10 import layers
from contest_record_v9 import dump
import json,sys,time
DIR=ROOT/".sim_out/v9/optical_train"
TEMP=DIR.parent/"bursts_train/batch01"
ALLOWED={"texture":"297412e62f72959c903014c53593889ef30e6213c26b0dbe7aeeed4a5996daac",
         "photo":"29325ee9867210739a2a03dc40dc0b6a012a8ef67cec62bb237b7de62be08e46"}
EXPOSURES="3d9ca442102752a026f73990c4223141f954593d71f9cfac34ae0a91f22c141b"
def signature():
    return dict(hashes("matrix"),transfer=sha(Path(__file__)),manifests=ALLOWED,static=EXPOSURES)

def sources():
    f=TEMP/"manifest.json"
    require(sha(f)==EXPOSURES,"unexpected burst manifest")
    manifest=get(f)
    require(manifest["parent"]==ALLOWED["photo"] and len(manifest["rows"])==40,"unknown frame origins")
    for source,digest in ALLOWED.items():
        g=DIR/source/"cases.json"
        require(sha(g)==digest,"unexpected training index")
        obj=get(g)
        require(obj["group"]==source and len(obj["rows"])==40,"invalid training selection")
        for i,record in enumerate(obj["rows"]):
            path=g.parent/f"view_{i:03}.npz"
            require(record["file"]==path.name and sha(path)==record["sha256"],"modified pair")
            yield source,i,path,record["cam"],("q","conf")
            if source=="photo":
                b=TEMP/f"burst_{i:03}.npz"
                group=manifest["rows"][i]
                require(i==group["index"] and group["sha256"]==sha(b),"changed burst")
                for method in ("pre","post"):yield method,i,b,record["cam"],(method,method+"_conf")

def predict(samples,cam):
    # This boundary is intentionally independent of filename, group and index.
    p,s,info=review(*samples,cam)
    prior=info["current"]
    old=dict(info["location"])
    old.pop("ms",None)
    initial=[prior[n] for n in ("L_mm","W_mm","H_mm")] if prior.get("valid") else None
    v,w,_=reconstruct(samples,cam,p,info)
    strict=layers(v,p,info)["strict"] if w is not None else np.array([],bool)
    result=dict(position=p,shape=s,prior=old,initial=initial,points=len(v),strict=int(strict.sum()))
    return json.loads(dump(result))

def run():
    t=time.perf_counter()
    data=[]
    start=signature()
    for group,i,path,cam,fields in sources():
        with np.load(path,allow_pickle=False) as a:
            arrays=tuple(a[k] for k in ("left","right",*fields))
        for a in arrays:
            require(a.shape==(720,1280),"changed resolution")
            a.flags.writeable=False
        row=predict(arrays,cam)
        data.append(dict(group=group,i=i,input=sha(path),prediction=row))
        if len(data)%5==0:print(len(data),round(time.perf_counter()-t,1),flush=True)
    require(signature()==start and len(data)==160,"incomplete transfer")
    return dict(train_only=True,physical=False,data=data,sources=start)

if __name__=="__main__":print(store(SIM/"texture_transfer_a.json",run(),True))

