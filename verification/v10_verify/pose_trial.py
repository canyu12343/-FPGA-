"""Counterfactual starting from the current meter on the frozen VGA inputs."""
from train_io import (image,catalog,require,sha,store,ROOT,INPUT_SHA,SIM,get,Path)
import baseline
from profile_trial import freeze
from silhouette_seed_v10 import FAIL
from pose_start_v10 import begin
from edge_profile_v10 import refine
from collections import Counter
from time import perf_counter
import sys

def code():
    a=[Path(__file__),ROOT/"software/host_pc/pose_start_v10.py",SIM/"v9_baseline.json",ROOT/"software/host_pc/edge_bundle_v9.py"]
    return {**freeze(),**{f.name:sha(f) for f in a}}
def run():
    start=perf_counter()
    pinned=code()
    inputs,_=catalog()
    priors=baseline.read()
    files={}
    for k in map(str,range(len(inputs))):
        item=inputs[k]
        val={}
        files[k]=val
        orig=priors[k]
        require(orig["raw"]==item["raw"],"mixed input")
        if orig["initial"]:
            l,r,q,c=image(item["raw"])
            try:
                t=begin((l,r),q,c,item["cal"],orig["initial"])
                val["seed"]=t
            except FAIL as e:
                val["reason"]=str(e)
                continue
            val["poses"]={}
            for method,crease in (("outer",False),("seams",True)):
                try:
                    pos,diag=refine((l,r),t,crease)
                    val["poses"][method]=pos.tolist()
                    val[method]=diag
                except FAIL as e:val[method]=dict(reason=str(e))
        if len(files)%100==0:print(len(files),round(perf_counter()-start,1),flush=True)
    require(code()==pinned,"implementation mismatch")
    result=dict(inputs=INPUT_SHA,sources=pinned,train_only=True,physical=False,data=files)
    print(store(SIM/"pose_a.json",result,True))
    print(Counter(r.get("reason","seed" if "seed" in r else "no initial") for r in files.values()))
    for tag in ("outer","seams"):print(tag,Counter(r[tag].get("reason","ok") for r in files.values() if tag in r))
if __name__=="__main__":run()
