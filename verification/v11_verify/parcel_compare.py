"""Take a paired RAM-only optical comparison via the already validated station."""
from carton_stats import audit,summarize,current,check,require,HTTPConnection,stamp,RESULTS,store,time,np,argparse,quote
from parcel_predict import comparisons,pins,NAMES,parcel_native
import cv2


def run(count):
    require(1<=count<=240,"short comparison")
    cv2.setNumThreads(1)
    _,geom,_=current()
    require(parcel_native.attach(),"native kernel missing")
    sources=pins()
    h=HTTPConnection("127.0.0.1",18613,timeout=2.)
    start=time.perf_counter()
    last=""
    rows={k:[] for k in NAMES}
    total=0
    try:
        while len(rows[NAMES[0]])<count:
            require(time.perf_counter()-start<max(30.,count*.75),"timed out")
            h.request("GET","/live?align=0&after="+quote(last,safe=""),headers={"X-OmniStereo":"osc9-v11"})
            r=h.getresponse();packet=r.read(3000000)
            if r.status==204 or (r.status==200 and r.getheader("Content-Type")=="application/json"):
                total+=1; time.sleep(.025);continue
            require(r.status==200,"unavailable")
            m,data=check(packet,geom)
            require(m["key"]!=last,"duplicate frame")
            last=m["key"]
            raw=memoryview(packet)[4+int.from_bytes(packet[:4],"little"):]
            for name,item in comparisons(m,raw).items():
                item.update(frame=m["frame"],key=last,age_ms=item["ms"]+m["age_ms"])
                v=audit(dict(m,shots=dict(carton=item)))
                rows[name].append(v)
            del raw,packet,data
    finally:h.close()
    require(sources==pins(),"changed build")
    dest=RESULTS/("parcel_compare_"+stamp())
    dest.mkdir()
    print(dest.name)
    metrics={k:summarize(x) for k,x in rows.items()}
    for k,s in metrics.items():
        print(k,s["faces"],s["models"],s["reasons"],s.get("dims"),s["ms"])
    print(store(dest/"numeric.json",dict(physical=True,continuous=False,accuracy_verified=False,
         version=sources,stats=metrics,rows=rows,idle_polls=total),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--count",type=int,default=48)
    run(**vars(p.parse_args()))
