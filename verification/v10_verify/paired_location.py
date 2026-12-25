"""Alternating-order development benchmark, four raw arrays only.

The model is never given keys, GT, geometry labels or dataset names. The
scoring subprocess subsequently reopens the sealed pair of results.
"""
from preview_benchmark import (inputs,digest,verify,signature,compare,dump,json,perf_counter,
     ROOT,SIM,Path,require,sha,stamp,store,catalog,get,measured,camera_ok,check_planes)
from geometry_v10.local_preview import refine
from geometry_v10.depth_preview import decide
import sys

def arms():
    return dict(local=refine,depth=decide)
def pins():
    return dict(signature(),bench=sha(Path(__file__)),
                depth=sha(ROOT/"software/host_pc/geometry_v10/depth_preview.py"),
                rigid=sha(ROOT/"software/host_pc/rigid_stereo_fit_v9.py"))

def run(tag,methods,source,label):
    require(tag in ("vga","matrix"),"TRAIN only")
    previous=catalog()[0] if tag=="vga" else get(SIM/"modes_a.json")["entries"]
    before=source()
    rows=[]
    for j,(k,h,a,cam) in enumerate(inputs(tag)):
        original=previous[k]["loc"] if tag=="vga" else previous[k]["result"]["old"]
        raw=digest(a)
        for im in a:im.flags.writeable=False
        pair=a[:2]
        q,c=a[2:]
        start=perf_counter()
        camera_ok(cam)
        check_planes(pair,q,c)
        prior=measured(q,c,cam,pair)
        ms=1000.*(perf_counter()-start)
        prior.pop("ms",None)
        err=compare(json.loads(dump(prior)),original)
        require(not err,"prior mismatch "+k+" "+err)
        record=dict(i=k,source=h,raw=raw,initial=original,initial_ms=ms)
        ordered=list(methods)
        z=j%len(ordered)
        for name in ordered[z:]+ordered[:z]:
            t=perf_counter()
            p=methods[name](prior,pair,q,c,cam)
            cost=1000.*(perf_counter()-t)
            require(p["found"]==prior["found"] and not p["field_verified"],"detection or authority changed")
            record[name]=dict(ms=cost,total_ms=ms+cost,location=json.loads(dump(p)))
        for name in methods:
            record[name]["observations"]=verify(a,cam,record[name]["location"])
        require(raw==digest(a) and not compare(json.loads(dump(prior)),original),"mutated raw or prior")
        rows.append(record)
        if len(rows)%80==0:print(tag,len(rows),flush=True)
    require(source()==before and len(rows)==(572 if tag=="vga" else 160),"partial experiment")
    f=SIM/f"{label}_{tag}_{stamp()}.json"
    print(f,store(f,dict(rows=rows,arms=list(methods),train_only=True,physical=False,tag=tag,source=before)),flush=True)
if __name__=="__main__":
    for t in sys.argv[1:]:run(t,arms(),pins,"sparse")
