"""Paired, alternating-order location benchmark on raw TRAIN observations."""
from preview_trial import (digest,pins,inputs,catalog,compare,dump,check_planes,
                           camera_ok,measured,observed,unpack,verify_measurements)
from train_io import Path,ROOT,SIM,stamp,sha,store,require,json,np,get
from geometry_v10.preview import decide
from geometry_v10.local_preview import refine
from time import perf_counter
import sys

def signature():
    return dict(pins(),runner=sha(Path(__file__)),local=sha(ROOT/"software/host_pc/geometry_v10/local_preview.py"))

def verify(s,cam,row):
    if row["route"]!="resampled":return None
    model=row["model"]
    v,w,_=observed(s,unpack(model["table"]),np.array(model["pose"]),model["sigma"],row["position"])
    verify_measurements(v,s[0],s[2],s[3],cam)
    return digest((v,w))

def run(tag):
    previous=catalog()[0] if tag=="vga" else get(SIM/"modes_a.json")["entries"]
    start=signature()
    rows=[]
    for j,(k,h,arrays,cam) in enumerate(inputs(tag)):
        o=previous[k]["loc"] if tag=="vga" else previous[k]["result"]["old"]
        before=digest(arrays)
        for a in arrays:a.flags.writeable=False
        pair=arrays[:2]
        q,c=arrays[2:]
        t=perf_counter()
        camera_ok(cam)
        check_planes(pair,q,c)
        prior=measured(q,c,cam,pair)
        elapsed=1000.*(perf_counter()-t)
        prior.pop("ms",None)
        err=compare(json.loads(dump(prior)),o)
        require(not err,"different baseline "+err)
        records=dict(i=k,source=h,initial=o,raw=before,initial_ms=elapsed)
        methods=[("full",decide),("local",refine)]
        if j%2:methods.reverse()
        for name,fn in methods:
            start_fit=perf_counter()
            a=fn(prior,pair,q,c,cam)
            ms=1000.*(perf_counter()-start_fit)
            require(a["found"]==prior["found"] and not a["field_verified"],"changed decision or release")
            records[name]=dict(ms=ms,total_ms=ms+elapsed,location=json.loads(dump(a)))
        for name,_ in methods:records[name]["observations"]=verify(arrays,cam,records[name]["location"])
        require(before==digest(arrays),"mutated raw input")
        rows.append(records)
        if len(rows)%80==0:print(tag,len(rows),flush=True)
    require(start==signature() and len(rows)==(572 if tag=="vga" else 160),"incomplete comparison")
    f=SIM/f"local_{tag}_{stamp()}.json"
    print(f,store(f,dict(rows=rows,train_only=True,physical=False,tag=tag,source=start)),flush=True)

if __name__=="__main__":
    for t in sys.argv[1:]:
        require(t in ("vga","matrix"),"unknown run")
        run(t)
