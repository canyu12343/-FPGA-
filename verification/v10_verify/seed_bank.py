"""TRAIN. Compute support and initial hypotheses before scoring anything."""
from train_io import (image,catalog,require,sha,store,ROOT,INPUT_SHA,SIM,get,Path)
from silhouette_seed_v10 import FAIL, seed
from collections import Counter
from time import perf_counter
import sys
SOURCES = [Path(__file__),ROOT/"software/host_pc/silhouette_seed_v10.py",
           Path(__file__).with_name("train_io.py")] + [
    ROOT/f"software/host_pc/{a}_v9.py" for a in ("contest_locator","tangent_cuboid","desk_registration",
                                     "udp_contest","rigid_kernels")]
def pins():
    return {p.relative_to(ROOT).as_posix():sha(p) for p in SOURCES}
def compute(folder,review=False):
    start=perf_counter()
    inputs,_=catalog()
    pinned=pins()
    files={}
    for k in map(str,range(len(inputs))):
        item=inputs[k]
        a=image(item["raw"])
        try:t=seed(a[:2],*a[2:],item["cal"],item["loc"])
        except FAIL as e:t=dict(reason=str(e) or type(e).__name__)
        files[k]=t
        if len(files)%100==0:print(len(files),round(perf_counter()-start,1),flush=True)
    require(pins()==pinned,"dependencies changed during run")
    result=dict(sha=INPUT_SHA,sources=pinned,train_only=True,physical=False,data=files)
    print(store(folder,result,review),Counter(r.get("reason","prepared") for r in files.values()))
def read(path):
    m=get(path)
    require(m["sha"]==INPUT_SHA and m["train_only"] and not m["physical"] and
            m["sources"]==pins() and len(m["data"])==572,"stale poses")
    return m["data"]
if __name__=="__main__":
    compute(SIM/(sys.argv[1]+".json"),"--check" in sys.argv)
