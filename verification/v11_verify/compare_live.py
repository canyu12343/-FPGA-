"""Paired on-board method comparison. No photos, Q6 arrays, or reference sizes written."""
from live_binding import (current, live, RESULTS, stamp, sha, store, require, stats, rates, CLOCK,
                          time, np, cv2, json, Path, Counter, mi)
from geometry_v11 import measure
import argparse

DEFAULT=("fast","hardware_gate","joint_H","v7","rigid","panels","live_model","anchored","live_fast")


def summary(data,methods):
    def spread(a):
        a=np.asarray(a)
        return [stats(k.tolist()) for k in a.T] if a.size else None
    results={}
    for k in methods:
        records=[v["runs"][k] for v in data]
        fits=[v["box"] for v in records if v.get("box")]
        dims=[v["dims"] for v in fits]+[v["dims"] for v in records if "dims" in v]
        pos=[v["surface"]["xyz"] for v in records if v.get("surface",{}).get("found")]
        results[k]=dict(returned=len(dims),localized=len(pos),surface=spread(pos),
                        dims=spread(dims),center=spread([b["xyz"] for b in fits]),
                        reasons=dict(Counter(str(v.get("reason") or v.get("surface",{}).get("reason") or
                                                 "located") for v in records)),
                        error=sum("error" in v for v in records),
                        ms=stats([v["ms"] for v in records]))
    return results


def run(count,methods):
    require(1<=count<=80 and len(set(methods))==len(methods),"sample count or duplicate routes")
    binding,geom,grid=current()
    d=RESULTS/("methods_"+stamp())
    d.mkdir()
    print(d.name,flush=True)
    store(d/"start.json",dict(binding=binding,methods=methods,n=count,reader=mi.version(),
                    entry=sha(Path(__file__)),solver=sha(Path(measure.__file__)),
                    geometry={p.name:sha(p) for p in Path(measure.__file__).parent.glob("*.py")},
                    camera=measure.camera(geom),known_truth=False))
    samples=[]
    rxrows=[]
    start=time.perf_counter()
    with live(geom,grid) as rx:
        for index in range(count):
            deadline=time.perf_counter()+6
            while True:
                now=time.perf_counter()
                if rx.closed or now>=deadline:raise RuntimeError(rx.failure or str(rx.dec.counts))
                _,ring,_,_=rx.read(now)
                if ring and now-ring[-1]["seconds"]<.080 and (
                    not samples or ring[-1]["seconds"]>samples[-1]["at"]):
                    f=ring[-1]
                    break
                time.sleep(.003)
            rxrows.extend(rx.drain()[0])
            cv2.setRNGSeed(472)
            np.random.seed(472)
            details=measure.describe(f)
            data=measure.planes(f)
            # Strict same-frame sector, foreground, and CCL coordinates.
            hw=geom.check(f)
            estimates={}
            for k in methods:
                r=measure.solve(f,geom,k,data)
                require(r["frame"]==details["frame"],"detached measurement")
                estimates[k]=r
            item=dict(at=f["seconds"],input=details,hardware=hw,runs=estimates)
            store(d/f"sample_{index:03}.json",item)
            samples.append(item)
            print(index,details["frame"]["id"],"HW",bool(hw["proposal"]),
                  [(k,r.get("reason") or r.get("surface",{}).get("reason") or "located",
                    [round(x,1) for x in (r.get("box") or r).get("dims",[])]) for k,r in estimates.items()],
                  flush=True)
            del f, data, ring
    end=time.perf_counter()
    rxrows.extend(rx.drain()[0])
    row=dict(summary=summary(samples,methods),count=count,physical=True,accuracy_verified=False,
             found_hw=sum(s["hardware"]["proposal"] is not None for s in samples),
             rx=rates(rxrows,end-start),validated=rx.dec.validated,counts=dict(rx.dec.counts),failure=rx.failure)
    store(d/"summary.json",row)
    print("SUMMARY",count,"RX",rx.dec.validated,"errors",rx.failure,"by method",
          {k:(v["localized"],v["returned"],v["ms"]["p50"]) for k,v in row["summary"].items()},flush=True)
    require(not rx.failure,"UDP error")
    return row

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--count",type=int,default=8)
    ap.add_argument("--methods",nargs="+",choices=DEFAULT,default=DEFAULT)
    args=ap.parse_args()
    run(args.count,args.methods)
