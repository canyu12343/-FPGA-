"""Read sealed synthetic pixel streams; predict alarm levels without renderer inputs."""
from dev_pixels import (np,get,sha,store,Path,WORK,require,time)
from geometry_v11 import sector_study as study
import udp_contest_v9 as wire
import argparse

SETS=dict(Range1=(8,10),Burst1=(48,10),Move1=(8,10),Front1=(20,42),Hazard1=(1,42))


def signature():
    return {p.name:sha(p) for p in (Path(__file__),Path(study.__file__),Path(wire.__file__))}


def path(key):
    require(key in SETS,"no real captures")
    d=WORK/("generated_"+key)
    require(d.resolve()==d,"link")
    return d


def dest(key,label):
    require(label.isalnum(),"label")
    return path(key)/("sector_predictions_"+label+".json")


def source(d,r):
    p=d/r["pixels"]
    require(p.parent==d and p.resolve()==p and p.name.startswith("synthetic_") and sha(p)==r["hash"],"pixel source")
    return np.frombuffer(p.read_bytes(),wire.DTYPE).reshape(480,640)


def predict(key,label):
    root=path(key)
    dst=dest(key,label)
    require(not dst.exists(),"new tag")
    n,m=SETS[key]
    pin=signature()
    records=[]
    start=time.perf_counter()
    for j in range(n):
        d=root/("group_%02d"%j)
        p=d/"summary.json"
        v=get(p)
        meta=v["inputs"]
        require(meta["generated_in_memory"] and not meta["physically_captured"] and
                len(v["frames"])==m and v["k"]==j,"not controlled")
        entries=[]
        for r in v["frames"]:
            a=source(d,r)
            pred=study.compare(a["disp_q"],a["conf"],meta["camera"])
            measured=r["status"]
            require(pred["levels"]["osc9"]==dict(sectors=measured["sectors"],severity=measured["global_alert"])
                and a.size-pred["pixels"][0]==measured["excluded"],"OSC9 disagreement")
            entries.append(dict(seq=r["seq"],hash=r["hash"],crc=r["crc"],**pred))
        records.append(dict(source=sha(p),items=entries))
    require(pin==signature(),"changed source")
    print("SEALED",key,n*m,store(dst,dict(records=records,code=pin,synthetic=True)),
          round(time.perf_counter()-start,1),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("label")
    p.add_argument("groups",nargs="+",choices=list(SETS))
    a=p.parse_args()
    for key in a.groups:predict(key,a.label)
