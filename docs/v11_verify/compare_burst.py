"""One frame vs eight frames at identical end times, local RAM only."""
from compare_live import (current,live,RESULTS,stamp,store,sha,Path,np,cv2,time,measure,rates,
                          summary,require,argparse)
from geometry_v11 import stationary


def run(n):
    binding,geom,grid=current()
    d=RESULTS/("static_"+stamp())
    d.mkdir()
    print(d.name,flush=True)
    store(d/"input.json",dict(binding=binding,count=n,solver=sha(Path(stationary.__file__)),
                              camera=measure.camera(geom),method="static8",known_truth=False))
    rows=[]
    samples=[]
    last=None
    start=time.perf_counter()
    with live(geom,grid) as rx:
        for k in range(n):
            deadline=time.perf_counter()+8.
            while True:
                now=time.perf_counter()
                if now>deadline or rx.closed:raise RuntimeError(rx.failure or str(rx.dec.counts))
                _,ring,_,_=rx.read(now)
                if len(ring)==8 and (last is None or ring[0]["seconds"]>last):break
                time.sleep(.004)
            last=ring[-1]["seconds"]
            rows.extend(rx.drain()[0])
            a=measure.solve(ring[-1],geom,"rigid")
            b=stationary.compare(ring,geom)
            require(b["frames"][-1]==a["frame"],"frame mismatch")
            r=dict(runs=dict(rigid=a,static8=b),frame=measure.describe(ring[-1]))
            store(d/f"pair_{k:03}.json",r)
            samples.append(r)
            print(k,[(s.get("reason"),(s.get("box") or {}).get("dims")) for s in (a,b)],
                  b.get("gate",{}).get("retained"),flush=True)
            del ring
    rows.extend(rx.drain()[0])
    s=summary(samples,("rigid","static8"))
    store(d/"summary.json",dict(methods=s,rate=rates(rows,time.perf_counter()-start),physical=True,
         accuracy_verified=False,error=rx.failure,received=rx.dec.validated))
    print("END",n,{k:v["returned"] for k,v in s.items()},flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--count",type=int,default=6)
    n=parser.parse_args().count
    require(1<=n<=60,"count")
    run(n)
