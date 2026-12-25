"""Local sensor diagnostic. Write numbers only, no images, arrays or cloud."""
from live_binding import (current, live, RESULTS, stamp, sha, store, require, stats, rates,
                          time, np, cv2, Path, Counter, mi)
from geometry_v11 import measure as m, stationary, ribbon, fixed_session as fs
import argparse

def inputs():
    root=Path(ribbon.__file__).parent
    files=[root/n for n in ("hull.py","ribbon.py","anchored.py","panels.py","visible.py",
                            "measure.py","stationary.py","fixed_session.py")]
    return {p.name:sha(p) for p in [*files,Path(__file__)]}

def analyze(data,cam,prop):
    start=time.perf_counter()
    result=ribbon.detect(data,cam,prop)
    return dict(result,ms=1.e3*(time.perf_counter()-start))


def summary(records):
    tests=[r for s in records for r in s.get("tests",())]
    def distribution(k):return stats([v[k] for r in tests for v in r.get("profiles",())])
    return dict(attempted=len(records),states=Counter(s["status"] for s in records),
                rejection=Counter(x for v in tests for x in v.get("issues",())),
                timing=stats([s["ms"] for s in records if "ms" in s]),
                clip=distribution("clipped"),crease_px=distribution("gap"),
                thickness_test_mm=distribution("thickness_mm"),
                returned=len([1 for r in tests if r.get("diagnostic_cuboid")]),
                front_width=stats([s["surface_mm"][0] for s in records if s.get("surface_mm")]),
                z=stats([s["surface"][2] for s in records if s.get("surface")]),
                bend_test_mm=stats([r["outline"]["thickness_mm"] for r in tests]),
                rise_px=stats([v for r in tests for v in r["outline"]["both"]["rise_px"]]))

def run(n):
    binding,geom,grid=current()
    key="cap_"+stamp()
    d=RESULTS/key
    d.mkdir()
    print(key,flush=True)
    require(1<=n<=80,"sample count")
    cam=m.camera(geom)
    code=inputs()
    store(d/"start.json",dict(binding=binding,reader=mi.version(),camera=cam,inputs=code,n=n))
    start=time.perf_counter()
    results=[]
    rxrows=[]
    previous=-1.
    with live(geom,grid) as rx:
        for i in range(n):
            lim=time.perf_counter()+7.
            while True:
                now=time.perf_counter()
                if rx.closed or now>=lim:raise RuntimeError(rx.failure or str(rx.dec.counts))
                _,frames,_,_=rx.read(now)
                if len(frames)==8 and frames[0]["seconds"]>previous and now-frames[-1]["seconds"]<.12:break
                time.sleep(.006)
            f=frames[-1]
            previous=f["seconds"]
            hw=geom.check(f)
            p=hw["proposal"]
            r=dict(frame=m.identity(f),signal=m.describe(f),guided=bool(p),
                   clipping=[float((v>=248).mean()) for v in (f["raw_left"],f["raw_right"])])
            r["single"]=analyze(m.planes(f),cam,p)
            try:
                fs.observe(frames,geom)
                median,checks=stationary.consensus(frames,geom)
                r["static"]=dict(analyze(median,cam,p),gate=checks)
            except m.NUMERIC as err:r["static"]=dict(status="unusable",because=str(err)[:80])
            print(i,r["frame"]["id"],r["single"]["status"],r["static"]["status"],flush=True)
            require(not r["single"].get("published") and not r["static"].get("published"),"diagnostics only")
            results.append(r)
            rxrows.extend(rx.drain()[0])
            del f,frames
    rxrows.extend(rx.drain()[0])
    require(not rx.failure and inputs()==code,"UDP or module drift")
    meta=dict(source=sha(d/"start.json"),inputs=code,records=results,truth=False,physical=True,
              received=rates(rxrows,time.perf_counter()-start),counts=dict(rx.dec.counts),
              saturated=stats([x for v in results for x in v["clipping"]]),
              single=summary([v["single"] for v in results]),static=summary([v["static"] for v in results]))
    print(store(d/"report.json",meta,True))
    print(key,n,meta["saturated"],meta["single"]["states"],meta["single"]["rejection"])

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--count",type=int,default=24)
    run(p.parse_args().count)
