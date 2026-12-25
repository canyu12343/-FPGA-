"""Same stereo tangent seed, new registration. Raw inputs, no annotations."""
from band_trial import code
from train_io import ROOT,Path,SIM,INPUT_SHA,catalog,image,store,sha,require,get
from band_outline_v10 import trial,evaluate,FAIL
from time import perf_counter
import sys

def pin():
    return {**code(),"band_outline_trial":sha(Path(__file__)),"band_outline":sha(ROOT/"software/host_pc/band_outline_v10.py")}

def predict():
    t=perf_counter()
    files=pin()
    inputs,_=catalog()
    out={}
    for k,it in inputs.items():
        l,r,q,c=image(it["raw"])
        try:
            proposal=trial((l,r),q,c,it["cal"],it["loc"])
            out[k]=evaluate((l,r),q,c,proposal)
        except FAIL as exc:out[k]=dict(reason=str(exc) or type(exc).__name__)
        if len(out)%25==0:print(len(out),round(perf_counter()-t,1),flush=True)
    require(files==pin() and len(out)==572,"changed run")
    return dict(train_only=True,physical=False,inputs=INPUT_SHA,sources=files,data=out)

def read():
    t=get(SIM/"band_outline_a.json")
    require(t["sources"]==pin() and t["inputs"]==INPUT_SHA,"unbound data")
    return t["data"]

if __name__=="__main__":print(store(SIM/"band_outline_a.json",predict(),True))
