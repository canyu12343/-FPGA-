"""Predict endpoint lengths from sealed RTL development observations without labels."""
from sector_predict import path,SETS,sha,Path,get,require,store,argparse
import json,subprocess

CASES=("Range1","Move1","Hazard1","Burst1")
BASE=Path(__file__).resolve()
SOLVER=BASE.parents[2]/"software/host_pc/geometry_v11/caliper.js"
NODE=BASE.with_name("caliper_batch.cjs")


def signature():
    return {p.name:sha(p) for p in (BASE,SOLVER,NODE)}


def run(key,label):
    require(label.isalnum() and key in CASES,"case")
    d=path(key)
    out=d/("caliper_"+label+".json")
    require(not out.exists(),"label exists")
    versions=signature()
    req=[]
    n,m=SETS[key]
    for k in range(n):
        f=d/("group_%02d"%k)/"summary.json"
        v=get(f)
        a=v["inputs"]
        require(v["k"]==k and a["generated_in_memory"] and not a["physically_captured"]
                and len(v["frames"])==m,"source")
        for i,s in enumerate(v["frames"]):
            req.append(dict(k=k,idx=i,series=key,sha=s["hash"],cam=a["camera"]))
    p=subprocess.run(["node",NODE],text=True,input=json.dumps(req),stdout=subprocess.PIPE,
                     timeout=160,check=True)
    data=json.loads(p.stdout)
    require(len(data["queries"])==75 and len(data["rows"])==n*m and versions==signature(),"mismatch")
    for x,y in zip(req,data["rows"],strict=True):
        require(all(x[k]==y[k] for k in ("k","idx","sha")) and len(y["values"])==75,"query order")
    print("SEALED",key,store(out,dict(**data,code=versions,development=True,physical=False),True),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("label")
    p.add_argument("series",nargs="+",choices=list(CASES))
    a=p.parse_args()
    for key in a.series:run(key,a.label)
