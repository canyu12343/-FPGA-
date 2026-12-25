"""Fixed-duration, volatile static trial on the real table. Numerical summaries only."""
from live_binding import current,live,RESULTS,Path,stats,stamp,store,time,np,sha,require,mi,reliable
from geometry_v11 import measure as m,burst,anchored,fixed_session as fs
from temporal_v7 import static_pair
from collections import Counter
import argparse


def trial(frames,geom):
    start=time.perf_counter()
    row=dict(first=m.identity(frames[0]),last=m.identity(frames[-1]))
    try:
        pair=fs.observe(frames,geom)
        row.update(change=float(burst.check(pair)))
        try:static_pair(pair);row["v7"]="accepted"
        except ValueError as exc:row["v7"]=str(exc)
        f=frames[-1]
        cam=m.camera(geom)
        hw=geom.check(f)["proposal"]
        for k,light,depth in (("last",False,False),("image",True,False),
                              ("depth",False,True),("both",True,True)):
            # Diagnostic comparison only, never transfer a new image or
            # a synthesized disparity to the live workstation.
            data=burst.observed(frames,pair,light=light,depth=depth)
            value=anchored.localize(data,cam,hw)
            kind=dict(reason=value["reason"],count=int(reliable(*data[2:]).sum()))
            if "plane" in value:
                p=value["plane"]
                kind.update(z=float(p["xyz"][2]),xspan=float(p["observed"][0]),yspan=float(p["observed"][1]),
                         coverage=float(p["coverage"]),spread=float(p["sigma_px"]),inliers=int(p["n"]))
            row[k]=kind
    except m.NUMERIC as e:row["invalid"]=str(e)[:80]
    return dict(row,ms=1.e3*(time.perf_counter()-start))


def run(n):
    binding,geom,grid=current()
    require(binding["epoch"] in (93,94) and 1<=n<=256,"mode")
    dest=RESULTS/("static_desk_"+stamp())
    dest.mkdir()
    print(dest.name,flush=True)
    store(dest/"start.json",dict(reader=mi.version(),binding=binding,observations=n,
        sources={p.name:sha(p) for p in (Path(__file__),Path(burst.__file__),Path(anchored.__file__),
                               Path(m.__file__),Path(fs.__file__))}))
    seen=set()
    rows=[]
    t0=time.perf_counter()
    with live(geom,grid) as rx:
        while time.perf_counter()-t0<20+4*n and len(rows)<n and not rx.closed:
            rx.drain()
            gen,ring,_,_=rx.read(time.perf_counter())
            if len(ring)<8 or any(f["frame_id"] in seen for f in ring[-8:]):
                time.sleep(.003)
                continue
            seen.update(f["frame_id"] for f in ring[-8:])
            rows.append(trial(ring[-8:],geom))
            if len(rows)%16==0:print("TAKEN",len(rows),flush=True)
    elapsed=time.perf_counter()-t0
    digest=store(dest/"numeric.json",rows)
    valid=[r for r in rows if "invalid" not in r]
    stable=[r for r in valid if r["change"]<=1]
    info=dict(elapsed=elapsed,source=digest,captured=True,truth=False,observed=len(rows),
             faults=Counter(r["invalid"] for r in rows if "invalid" in r),stable=len(stable),
             v7=Counter(r["v7"] for r in valid),time_ms=stats([r["ms"] for r in valid]),
             change=stats([r["change"] for r in valid]),frames=rx.dec.validated,udp=dict(rx.dec.counts),
             used=len(seen),methods={})
    for k in ("last","image","depth","both"):
        a=[r[k] for r in stable]
        group=[p for p in a if "z" in p]
        info["methods"][k]=dict(reasons=Counter(p["reason"] for p in a),accepted=len(group),
              **{s:stats([p[s] for p in group]) for s in ("z","xspan","yspan","spread","count","coverage","inliers")})
    store(dest/"summary.json",info)
    print("MEASURED",info["observed"],info["stable"],info["faults"],info["v7"],info["change"],info["udp"])
    for k,v in info["methods"].items():print(k,v["accepted"],v["z"],v["spread"])
    require(not rx.failure and len(rows)==n and len(seen)==8*n,"incomplete stream")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--count",type=int,default=96)
    run(p.parse_args().count)
