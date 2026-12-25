"""Interleave full and short-circuited evaluation on the same sealed wire views."""
from train_io import catalog,image,np,ROOT,SIM,stamp,sha,require,Path,store
from rebuild_v10 import compare,projection,hashes
from position_refit_v10 import review
from lazy_geometry_v10 import infer
from contest_record_v9 import dump
from time import perf_counter
import json

def run():
    a,m=catalog()
    keys=[k for k,e in m.items() if e["key"][0]=="wire"]
    require(len(keys)==12,"wire data missing")
    start=dict(hashes("vga"),runner=sha(Path(__file__)),engine=sha(ROOT/"software/host_pc/lazy_geometry_v10.py"))
    entries=[]
    infer(*image(a[keys[0]]["raw"]),a[keys[0]]["cal"])
    for i,k in enumerate(keys):
        samples=image(a[k]["raw"])
        cam=a[k]["cal"]
        out={}
        times={}
        for version in (("full","lazy") if i%2==0 else ("lazy","full")):
            fn=review if version=="full" else infer
            before=perf_counter()
            p,s,rec,*rest=fn(*samples,cam)
            times[version]=round(1000.*(perf_counter()-before),3)
            if rest:steps={n:list(b["result"]) for n,b in rest[0].items()}
            out[version]=json.loads(dump(dict(position=p,decision=s,model=projection(p,rec))))
        err=compare(out["full"],out["lazy"],"review")
        print(k,err,times,steps,flush=True)
        require(not err,"changed result "+err)
        entries.append(dict(i=k,ms=times,raw=a[k]["raw"],steps=steps))
    result=dict(train_only=True,physical=False,wire=True,count=len(entries),sources=start,entries=entries)
    for method in ("full","lazy"):
        values=[r["ms"][method] for r in entries]
        result[method]=dict(sum_ms=sum(values),p50_p90_ms=np.percentile(values,[50,90]).tolist())
        print(method,result[method])
    print(store(SIM/f"lazy_timing_{stamp()}.json",result))
if __name__=="__main__":run()
