"""Live hardware entry. Run only after routing, volatile programming and successful optical audit."""
from live_binding import (current, live, mi, RESULTS, WORK, stamp, store, sha, Path, time, threading)
from geometry_v11 import dashboard,face_native,field_window,table_native
from geometry_v10 import box_native_v10 as box_native
import argparse, webbrowser, os


def serve(port=18613,open_view=False,seconds=0,reference=False,*,monitor=None):
    binding,geom,grid=current()
    kernels={}
    if not reference:
        if table_native.attach():kernels["table"]=sha(table_native.MODULE)
        if box_native.attach():kernels["box"]=sha(box_native.MODULE)
        if geom.wire.epoch in (93,94,95) and face_native.attach():kernels["surface"]=sha(face_native.MODULE)
    dest=RESULTS/("station_"+stamp())
    dest.mkdir()
    files=[Path(__file__),*dashboard.HERE.glob("*.py"),face_native.SOURCE]
    files.extend(dashboard.HERE/v[0] for v in dashboard.STATIC.values())
    store(dest/"start.json",dict(binding=binding,reader=mi.version(),port=port,kernels=kernels,
          files={p.name:sha(p) for p in files},seconds=seconds))
    begin=time.perf_counter()
    print(dest.name,flush=True)
    with live(geom,grid,decoder=monitor) as rx:
        pipe=dashboard.Pipeline(rx,geom,compiled="surface" in kernels,trial=field_window.Window(dest))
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
    recent=dashboard.np.array(list(pipe.latency))
    extra=dict(accepted=dict(pipe.candidates),n=len(recent))
    if len(recent):
        for j,key in enumerate(("kernel_ms","rx_to_localization_ms")):
            extra[key]=dashboard.np.percentile(recent[:,j],[50,95,100]).tolist()
    store(dest/"summary.json",dict(surface=extra,tracking=dict(pipe.follow.counts),elapsed=time.perf_counter()-begin,shots=pipe.n,errors=pipe.errors,
              sent=pipe.n_out,udp=dict(rx.dec.counts),complete=rx.dec.validated,spool=rx.details(),
              failure=rx.failure,peak=rx.high_water))
    if rx.failure:raise RuntimeError(rx.failure)
    return dest,rx.dec


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--port",type=int,default=18613)
    p.add_argument("--open",action="store_true")
    p.add_argument("--seconds",type=int,default=0)
    p.add_argument("--reference",action="store_true",help="Run the original Python comparison path")
    a=p.parse_args()
    serve(a.port,a.open,a.seconds,a.reference)
