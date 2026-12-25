"""A correlated material model versus independent exterior tiles on the same poses."""
from band_outline_trial import read,pin
from train_io import ROOT,Path,SIM,INPUT_SHA,catalog,image,require,sha,store,get
from radiance_trial import proposals
from patch_radiance_v10 import fit,FAIL
import sys,time
def links():
    return {**pin(),"outline_a":sha(SIM/"band_outline_a.json"),"patch_trial":sha(Path(__file__)),
            "optics":sha(ROOT/"software/host_pc/patch_radiance_v10.py")}
def items(mode):
    if mode=="new":
        for k,v in read().items():yield k,({"dense":v["seed"]} if "seed" in v else {})
    elif mode=="original":yield from proposals()
    else:raise ValueError("unknown trial")

def run(mode):
    t=time.perf_counter()
    hashes=links()
    inputs,_=catalog()
    out={}
    for k,entry in items(mode):
        a={}
        if entry:
            imgs=image(inputs[k]["raw"])[:2]
            for name,h in entry.items():
                try:
                    pose,info=fit(imgs,h)
                    a[name]=dict(q=pose.tolist(),stats=info)
                except FAIL as e:a[name]=dict(reason=str(e) or type(e).__name__)
        out[k]=a
        if len(out)%25==0:print(len(out),round(time.perf_counter()-t,1),flush=True)
    require(links()==hashes and out.keys()==inputs.keys(),"changed predictions")
    return dict(inputs=INPUT_SHA,sources=hashes,train_only=True,physical=False,mode=mode,data=out)
if __name__=="__main__":
    for tag in sys.argv[1:]:
        require(tag in ("new","original"),"unknown trial")
        print(store(SIM/f"patch_{tag}_a.json",run(tag),True),flush=True)
