"""Live hardware entry. Run only after routing, volatile programming and successful optical audit."""
from live_binding import (current, live, mi, RESULTS, WORK, stamp, store, sha, Path, time, threading)
from geometry_v11 import dashboard
import argparse, webbrowser, os


def serve(port=18613,open_view=False,seconds=0):
    binding,geom,grid=current()
    dest=RESULTS/("station_"+stamp())
    dest.mkdir()
    files=[Path(__file__),Path(dashboard.measure.__file__),Path(dashboard.__file__)]
    files.extend(dashboard.HERE/v[0] for v in dashboard.STATIC.values())
    store(dest/"start.json",dict(binding=binding,reader=mi.version(),port=port,
          files={p.name:sha(p) for p in files},seconds=seconds))
    begin=time.perf_counter()
    print(dest.name,flush=True)
    with live(geom,grid) as rx:
        pipe=dashboard.Pipeline(rx,geom)
        with dashboard.Server(pipe,port) as srv:
            srv.timeout=.1
            print(srv.origin,flush=True)
            pipe.start()
            if open_view:webbrowser.open(srv.origin)
            try:
                previous=begin
                while not rx.closed and not (dest/"stop").exists():
                    srv.handle_request()
                    t=time.perf_counter()
                    if seconds and t-begin>=seconds:break
                    if t-previous>=30:
                        print("frames",rx.dec.validated,"shots",pipe.n,"faults",pipe.errors,flush=True)
                        previous=t
            except KeyboardInterrupt:pass
            finally:pipe.close()
    store(dest/"summary.json",dict(elapsed=time.perf_counter()-begin,shots=pipe.n,errors=pipe.errors,
              sent=pipe.n_out,udp=dict(rx.dec.counts),complete=rx.dec.validated,spool=rx.details(),
              failure=rx.failure,peak=rx.high_water))
    if rx.failure:raise RuntimeError(rx.failure)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--port",type=int,default=18613)
    p.add_argument("--open",action="store_true")
    p.add_argument("--seconds",type=int,default=0)
    a=p.parse_args()
    serve(a.port,a.open,a.seconds)
