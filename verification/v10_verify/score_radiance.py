"""Physically paired TRAIN controls. Score each source even if another one is available."""
from train_io import (np,sha,get,store,SIM,INPUT_SHA,require,Path)
from score import refs,dimensions,dist
from radiance_trial import code_hashes,proposals
from silhouette_seed_v10 import geometry,unpack
import sys

def run(label):
    p=SIM/(label+".json")
    frozen=get(p)
    require(frozen["sources"]==code_hashes() and frozen["inputs"]==INPUT_SHA and frozen["train_only"]
            and not frozen["physical"],"not the pinned estimator")
    data=frozen["data"]
    sources=dict(proposals())
    result={}
    for k,z,key,obj in refs():
        s={}
        result[k]=dict(positive=bool(obj),z=z,scores=s)
        if not obj:continue
        m,truth=obj
        for name,row in data[k].items():
            if "q" not in row:continue
            table=unpack(sources[k][name]["table"])
            q=np.asarray(row["q"])
            center=geometry(q,table)[0]
            s[name]=dict(dimensions(q[3:],m,z),center_mm=float(np.linalg.norm(center-m["center"])))
    for z in (0,500,1000,2000,3000):
        for name in ("observed","outline"):
            part=[r["scores"][name] for r in result.values() if name in r["scores"] and (not z or r["z"]==z)]
            print(z,name,len(part),sum(v['good'] for v in part),dist([v["max_pct"] for v in part]))
    print(store(SIM/(label+"_scores.json"),dict(rows=result,source=sha(p),code=sha(Path(__file__)),
              train_only=True,physical=False),True))
if __name__=="__main__":
    for x in sys.argv[1:]:run(x)
