"""Read the recorded v9 observations after checking input and implementation seals."""
from train_io import (ROOT,SIM,Path,np,get,sha,require,store,catalog,INPUT_SHA)
from edge_bundle_v9 import geometry
from silhouette_seed_v10 import scene_dict
import sys

KEYS=("H_mm","plane_d","plane_n","center_table_mm","dims_xy_mm","yaw_rad",
      "desk_noise_px","publishable","top_points","route","valid","L_mm","W_mm")

def extract():
    from optical_trial import BASE,checked_bank
    bank={n:(root/n,a) for f in BASE for root,m in [checked_bank(f)] for n,a in m['files'].items()}
    inp,groups=catalog()
    data={}
    for k,item in inp.items():
        key=groups[k]["key"]
        p,a=bank["_".join(map(str,key))+".json"]
        r=get(p)
        require(sha(p)==a["sha256"] and r["input"]==item["raw"] and
                r["camera"]==item["cal"] and list(key)==a["key"],"different observations")
        x=r["trace"].get("first",{})
        entry=dict(raw=item["raw"],sealed=a["sha256"],station=r["prior"].get("dimensions_mm"),
                   panel=r["result"].get("dimensions_mm"),initial=None)
        if x.get("valid"):
            entry["initial"]={t:x[t] for t in KEYS if t in x}
            try:
                q,sc=geometry(x,item["cal"])
                entry.update(pose=q.tolist(),table=scene_dict(sc))
            except ValueError:pass
        data[k]=entry
    return dict(data=data,sha=INPUT_SHA,physical=False,train_only=True,
                upstream=[sha(p) for p in BASE],reader=sha(Path(__file__)))
def read():
    path=SIM/"v9_baseline.json"
    m=get(path)
    require(m["sha"]==INPUT_SHA and m["reader"]==sha(Path(__file__)) and m["train_only"]
            and not m["physical"] and len(m["data"])==572,"changed baseline")
    return m["data"]
if __name__=="__main__":
    out=extract()
    print(store(SIM/"v9_baseline.json",out,True))
    print("usable",sum("pose" in q for q in out["data"].values()))
