"""Two-eye motion control and sample-weighted XYZ, VGA development only."""
from train_io import (image,catalog,require,sha,store,ROOT,INPUT_SHA,SIM,get,Path)
from seed_bank import read
from profile_trial import freeze
from silhouette_seed_v10 import FAIL
from relief_pair_v10 import diagnostics
from collections import Counter
from time import perf_counter
import sys

def pins():
    f=[Path(__file__),ROOT/"software/host_pc/relief_pair_v10.py",
       ROOT/"software/host_pc/parallax_field_v9.py",ROOT/"software/host_pc/area_center_v9.py", SIM/"profile_a.json",
       SIM/"seeds_a.json"]
    return {**freeze(),**{x.name:sha(x) for x in f}}

def run():
    start=perf_counter()
    inputs,_=catalog()
    pinned=pins()
    seeds=read(SIM/"seeds_a.json")
    profile=get(SIM/"profile_a.json")
    require(profile["seed"]==pinned["seeds_a.json"] and profile["sources"]==freeze(),"mixed seeds")
    files={}
    for k in map(str,range(len(inputs))):
        item=inputs[k]
        val={}
        files[k]=val
        t=seeds[k]
        if "start" in t:
            l,r,q,c=image(item["raw"])
            for name,p in dict(start=t["start"],**profile["data"][k]["poses"]).items():
                try: val[name]=diagnostics((l,r),q,c,t,p)
                except FAIL as e: val[name]=dict(reason=str(e) or type(e).__name__)
        if len(files)%100==0:print(len(files),round(perf_counter()-start,1),flush=True)
    require(pins()==pinned,"implementation mismatch")
    result=dict(inputs=INPUT_SHA,sources=pinned,train_only=True,physical=False,data=files)
    print(store(SIM/"relief_a.json",result,True))
    for tag in ("start","outer","seams"):print(tag,Counter(r[tag].get("reason","ok") for r in files.values() if tag in r))
if __name__=="__main__":run()
