"""Identical image evidence for a proposal from the previous v9 meter."""
from train_io import (image,catalog,require,sha,store,ROOT,INPUT_SHA,SIM,get,Path)
from pose_trial import code
from relief_trial import pins
from silhouette_seed_v10 import FAIL
from relief_pair_v10 import diagnostics
from collections import Counter
from time import perf_counter
def tag():
    return {**code(),**pins(),"pose_relief":sha(Path(__file__)),"pose":sha(SIM/"pose_a.json")}
def run():
    start=perf_counter()
    inputs,_=catalog()
    pinned=tag()
    profile=get(SIM/"pose_a.json")
    require(profile["sources"]==code(),"mixed seeds")
    files={}
    for k in map(str,range(len(inputs))):
        item=inputs[k]
        val={}
        files[k]=val
        rec=profile["data"][k]
        if "seed" in rec:
            t=rec["seed"]
            l,r,q,c=image(item["raw"])
            for name,p in dict(start=t["start"],**rec["poses"]).items():
                try: val[name]=diagnostics((l,r),q,c,t,p)
                except FAIL as e: val[name]=dict(reason=str(e) or type(e).__name__)
        if len(files)%100==0:print(len(files),round(perf_counter()-start,1),flush=True)
    require(tag()==pinned,"implementation mismatch")
    result=dict(inputs=INPUT_SHA,sources=pinned,train_only=True,physical=False,data=files)
    print(store(SIM/"pose_relief_a.json",result,True))
    for method in ("start","outer","seams"):print(method,Counter(r[method].get("reason","ok") for r in files.values() if method in r))
if __name__=="__main__":run()
