"""Independent checks of the producer, with no camera or personal browser."""
from test_parcel_shot import setup,shot,m,require
from geometry_v11 import parcel_stream
from test_carton_window import Clock
import threading,time
from concurrent.futures import ThreadPoolExecutor


def fences():
    p,builder,_=setup()
    p.stream_cartons=True
    p.parcel_solver=shot.Exposures(crease=True)
    ch=parcel_stream.Stream(p,.3)
    try:
        # No demand means no acquisition or inference.
        time.sleep(.04)
        require(not ch.counts and ch.last is None,"background work without demand")
        barrier=threading.Barrier(5)
        def request(_):
            barrier.wait(timeout=1.)
            return ch.read("")
        with ThreadPoolExecutor(max_workers=5) as pool:
            batch=list(pool.map(request,range(5)))
        require(sum(not meta["shots"]["carton"]["shared"] for meta,_ in batch)==1,
                "duplicated inference")
        origin=p.rx.frames[-1]
        for meta,raw in batch:
            item=meta["shots"]["carton"]
            require(raw is origin["raw"] and meta["frame"]==item["frame"]==m.identity(origin)
                    and item["age_ms"]>=item["host_ms"] and item["box"],"crossed output")
        require(ch.counts["solved"]==1 and p.n_out==5,"counting HTTP instead of solves")
        a=ch.last
        def fresh():
            return [a[0],a[1],time.perf_counter(),0]
        def expects_expired(slot):
            require(ch.exact(slot,time.perf_counter()) is None,"stale output")
        expires=fresh()
        expires[2]-=.10
        expects_expired(expires)
        p.rx.gen+=1
        expects_expired(fresh())
        p.rx.gen-=1
        old=p.rx.frames
        for k in ("frame_id","crc32","calib_id","cfg_epoch","generation","raw"):
            changed=memoryview(origin["raw"]).tobytes() if k=="raw" else origin[k]+1
            p.rx.frames=[*old[:-1],dict(origin,**{k:changed})]
            expects_expired(fresh())
        p.rx.frames=old
        p.rx.closed=True
        expects_expired(fresh())
        p.rx.closed=False
        p.rx.failure="simulated fault"
        expects_expired(fresh())
        p.rx.failure=""
        p.auto_desk.end()
        expects_expired(fresh())
    finally:
        ch.close()
        require(not ch.worker.is_alive(),"producer not stopped")
    print("PASS same frame, 5 read requests, 1 inference, generation/CRC/raw/profile/age/desk fences")


def pace():
    p,_,_=setup()
    p.stream_cartons=True
    source=p.rx.frames[-1]
    p.rx=Clock(source,source,type("State",(),{"busy":False})())
    # Numerical kernel throughput is measured separately. Prove a slow viewer
    # neither starves the worker nor creates a backlog of stale HTTP frames.
    calls=[]
    def measured(meta,raw):
        calls.append(meta["key"])
        return dict(method="carton",reason="synthetic_refusal")
    p.parcel_solver=measured
    ch=parcel_stream.Stream(p,.3)
    try:
        first,_=ch.read("")
        time.sleep(.26)
        second,_=ch.read(first["key"])
        require(3<second["frame"]["id"]-first["frame"]["id"]<=12 and
                ch.counts["solved"]>=6 and len(calls)==len(set(calls)) and p.n_out==2,
                "viewer is still driving solves")
        time.sleep(.60)
        n=len(calls)
        time.sleep(.12)
        require(n==len(calls) and ch.last is None and not ch.counts["errors"],"producer not idle")
        third,_=ch.read(second["key"])
        require(third["frame"]["id"]-second["frame"]["id"]>=16,"stale resume")
    finally:ch.close()
    print("PASS independent acquisition, releases idle exposure, skips backlog on resume")


if __name__=="__main__":
    fences()
    pace()
