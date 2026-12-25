"""E99 test of local motion isolation. No UI, no saved frames, no firmware change."""
import argparse
from collections import Counter
import time
from pathlib import Path
from dev_pixels import np,cv2,sha,stamp,store,RESULTS,require
from udp_contest_v9 import DTYPE
from geometry_v11 import measure,stationary
from geometry_v11.optics import native
from geometry_v11.quality import cloud_input,stationary_hull as gate
from geometry_v11.studio import gauge
from geometry_v11.studio.stream import Rates
from reader_budget import preferred
from live_binding import current


def verify(entry,geom):
    geom.identity(entry)
    cert=entry["certificate"]
    require(abs(cert["skew_lines"])<=1. and cert["loc_ok"] and not cert["loc_error"],"sync_or_locator")
    info=measure.describe(entry)
    require(not info["dark"] and not info["dim"],"poor_signal")
    return np.frombuffer(entry["raw"],DTYPE).reshape(480,640)


def ident(entry):
    x=measure.identity(entry)
    x["arrival"]=entry["seconds"]
    return x


def validate_after(base,f):
    a,b=ident(base),ident(f)
    require(all(a[name]==b[name] for name in ("epoch","cal","generation")) and
            gauge.clock_matches(a,b) and 0<((b["id"]-a["id"])&0xffffffff)<=90 and
            0.<b["arrival"]-a["arrival"]<3.15,"changed_source")


def challenge(source,rates,seed,geom,before,until):
    # The solver may take longer than one frame to initialize. Permit a
    # gap to the new challenge, never a gap between the two witnesses.
    while time.monotonic()<until and not source.closed:
        rates.ingest(source.drain()[0])
        now=time.perf_counter()
        ring=source.read(now)[1]
        if len(ring)==8 and 1<((ring[-1]["frame_id"]-before["frame_id"])&0xffffffff)<0x80000000:
            stationary.order(ring)
            require(-.002<=now-ring[-1]["seconds"]<.45,"stale")
            latest=ring[-2:]
            votes=[]
            for frame in latest:
                validate_after(before,frame)
                data=verify(frame,geom)
                votes.append(seed.challenge(data))
            dims=np.array([b["dims"] for b in votes])
            return dict(change_pct=np.round(100.*np.ptp(dims,axis=0)/dims.mean(0),3).tolist(),
                 end=latest[-1]["frame_id"],count=len(votes))
        time.sleep(.005)
    raise ValueError("pending_frames")


def run(seconds,boost):
    cv2.setNumThreads(1)
    require(10<=seconds<=120 and native.connect(),"setup")
    _,geom,grid=current()
    require(geom.wire.epoch==99,"E99 required")
    rays=gate.movement.Rays(grid)
    cam=measure.camera(geom)
    rates=Rates()
    traces=[]
    seen=set()
    rx=cloud_input.live(geom,grid,reader="direct")
    with (preferred(rx) if boost else rx) as source:
        until=time.monotonic()+seconds
        while time.monotonic()<until and not source.closed:
            rates.ingest(source.drain()[0])
            now=time.perf_counter()
            ring=source.read(now)[1]
            if len(ring)!=8 or any(f["frame_id"] in seen for f in ring):
                time.sleep(.006)
                continue
            before=ring[-1]
            seen.update(f["frame_id"] for f in ring)
            row=dict(first=ring[0]["frame_id"],last=before["frame_id"],phase="capture")
            try:
                require(-.002<=now-before["seconds"]<.45,"stale")
                stationary.order(ring)
                raw=tuple(verify(f,geom) for f in ring)
                seed=gate.nominate(raw,cam,rays,row)
                row["phase"]="proposal"
                row["tracking"]=challenge(source,rates,seed,geom,before,min(until,time.monotonic()+1.1))
                seen.update((row["tracking"]["end"],(row["tracking"]["end"]-1)&0xffffffff))
                row["phase"]="confirmed"
                row["outcome"]="local" if seed.zones is not None else "strict"
            except measure.NUMERIC as exc:
                row["outcome"]=str(exc)[:72]
            row["ms"]=round(1000.*(time.perf_counter()-now),2)
            traces.append(row)
            if len(traces)%10==0:print(len(traces),dict(Counter(x["outcome"] for x in traces)),flush=True)
    rates.ingest(source.drain()[0])
    require(not source.failure,"receiver failure")
    summary=rates.report()
    stat=dict(checked=len(traces),original_still=sum(r.get("changed") is False for r in traces),
        rx_hz=summary.get("rx_hz"),hardware_hz=summary.get("hardware_hz"),
        phases=dict(Counter(r["phase"] for r in traces)),answers=dict(Counter(r["outcome"] for r in traces)))
    deps=[Path(p.__file__) for p in (gate,gate.movement,gate.automatic,cloud_input)]
    deps.append(Path(__file__))
    out=RESULTS/("isolated_change_"+stamp()+".json")
    digest=store(out,dict(summary=stat,checks=traces,rx=summary,
          experiment_only=True,epoch=99,hardware=True,accuracy_verified=False,
          stored_images=False,source={p.name:sha(p) for p in deps},prefer_reader=boost))
    print(stat,flush=True)
    print(out.name,digest)
    require(traces,"no complete octet")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--seconds",type=int,default=30)
    p.add_argument("--prefer-reader",action="store_true")
    args=p.parse_args()
    run(args.seconds,args.prefer_reader)
