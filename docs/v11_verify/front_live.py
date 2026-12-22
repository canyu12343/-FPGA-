"""Current desk, disjoint native windows. No image output or dimension truth."""
from live_binding import current,live,RESULTS,Path,stats,stamp,store,time,np,sha,require,mi
from geometry_v11 import measure as m,burst,turn,front_fit
from collections import Counter
import argparse


def sample(frames,geom):
    row=dict(first=m.identity(frames[0]),last=m.identity(frames[-1]))
    for tag in ("stereo_panel","frontal"):
        t=time.perf_counter()
        try:
            if tag=="stereo_panel":
                burst.guard(frames,geom)
                result=turn.take(frames,geom)
            else:result=front_fit.take(frames,geom)
            row[tag]=dict(reason="surface",span=result["span"],rise=result["rise"],
                z=result["xyz"][2],samples=result["samples"])
        except m.NUMERIC as ex:row[tag]=dict(reason=str(ex)[:80])
        row[tag]["ms"]=1.e3*(time.perf_counter()-t)
    return row


def run(n):
    binding,geom,grid=current()
    require(binding["epoch"] in (94,95,96,97) and 1<=n<=48,"binding or count")
    dest=RESULTS/("front_only_"+stamp())
    dest.mkdir()
    print(dest.name,flush=True)
    store(dest/"start.json",dict(reader=mi.version(),binding=binding,observations=n,
         sources={p.name:sha(p) for p in (Path(__file__),Path(burst.__file__),Path(turn.__file__),
                              Path(m.__file__),Path(front_fit.__file__))}))
    used=set()
    rows=[]
    start=time.perf_counter()
    with live(geom,grid) as rx:
        while time.perf_counter()-start<20+7*n and len(rows)<n and not rx.closed:
            rx.drain()
            _,seq,_,_=rx.read(time.perf_counter())
            if len(seq)<8 or any(f["frame_id"] in used for f in seq[-8:]):
                time.sleep(.003)
                continue
            used.update(f["frame_id"] for f in seq[-8:])
            rows.append(sample(seq[-8:],geom))
            if len(rows)%8==0:print("OBSERVED",len(rows),flush=True)
    digest=store(dest/"numeric.json",rows)
    summary=dict(elapsed=time.perf_counter()-start,source=digest,calibrated=True,truth=False,
           assumed_adjacency=False,volume=False,n=len(rows),frames=rx.dec.validated,udp=dict(rx.dec.counts))
    for tag in ("stereo_panel","frontal"):
        obs=[r[tag] for r in rows]
        out=dict(reasons=Counter(r["reason"] for r in obs),
                 metrics={k:stats([r[k] for r in obs if k in r]) for k in ("span","rise","z","ms")})
        print(tag,out["reasons"],{k:v["p50"] if v else None for k,v in out["metrics"].items()})
        summary[tag]=out
    store(dest/"summary.json",summary)
    require(len(used)==len(rows)*8==n*8 and not rx.failure,"incomplete")


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--count",type=int,default=24)
    run(cli.parse_args().count)
