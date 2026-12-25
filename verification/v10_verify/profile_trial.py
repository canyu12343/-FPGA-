"""Freeze two model predictions per TRAIN observation for scoring."""
from train_io import (image,catalog,require,sha,store,ROOT,INPUT_SHA,SIM,get,Path)
from seed_bank import read,pins
from edge_profile_v10 import refine
from silhouette_seed_v10 import FAIL
from collections import Counter
from time import perf_counter
import sys

def freeze():
    return dict(pins(),profile=sha(ROOT/"software/host_pc/edge_profile_v10.py"),trial=sha(Path(__file__)))

def compute(path,folder,review=False):
    start=perf_counter()
    inputs,_=catalog()
    pinned=freeze()
    initial=read(path)
    original=sha(path)
    files={}
    for k in map(str,range(len(inputs))):
        item=inputs[k]
        init=initial[k]
        val={}
        if "start" in init:
            images=image(item["raw"])[:2]
            val["poses"]={}
            for method,crease in (("outer",False),("seams",True)):
                try:
                    q,diag=refine(images,init,crease)
                    val["poses"][method]=q.tolist()
                    val[method]=diag
                except FAIL as e:val[method]=dict(reason=str(e) or type(e).__name__)
        files[k]=val
        if len(files)%100==0:print(len(files),round(perf_counter()-start,1),flush=True)
    require(freeze()==pinned and sha(path)==original,"dependencies changed during run")
    result=dict(seed=original,inputs=INPUT_SHA,sources=pinned,train_only=True,physical=False,data=files)
    print(store(folder,result,review))
    for tag in ("outer","seams"):print(tag,Counter(r[tag].get("reason","ok") for r in files.values() if tag in r))
if __name__=="__main__":
    compute(SIM/(sys.argv[1]+".json"),SIM/(sys.argv[2]+".json"),"--check" in sys.argv)
