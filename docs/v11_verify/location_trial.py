"""Real, in-memory, paired timing study. Never scores an unlabeled target as accurate."""
from live_binding import (current, live, RESULTS, Path, stats, rates, stamp, store, time, np, sha, require, mi)
from geometry_v11 import measure,anchored,visible,face_native
from geometry_v10 import box_native_v10 as native
from collections import Counter
import argparse


def distribution(values):
    return None if not values else [stats(v.tolist()) for v in np.asarray(values).T]

def report(observed,sampled,duration,reader):
    found=[q for q in observed if q["certificate"]["found"]]
    clocks=[q["certificate"]["location_ms"] for q in found]
    hw=[[c[k] for k in ("x_mm","y_mm","z_mm")] for c in (f["certificate"] for f in found)]
    positions=[q for q in sampled if "xyz" in q]
    return dict(duration_s=duration,receiver=reader,frames=len(observed),rates=rates(observed,duration),
                sampled=len(sampled),unprocessed=len(observed)-len(sampled),
                hits=len(positions),hardware_candidates=len(found),hardware_xyz=distribution(hw),
                hardware_detection_ms=stats(clocks),max_alert_ms=max(x["certificate"]["alert_ms"] for x in observed),
                reasons=dict(Counter(r["reason"] for r in sampled)),seen_xyz=distribution([r["xyz"] for r in positions]),
                spans=distribution([r["projected"] for r in positions]),results_per_second=len(positions)/duration,
                seen_uv=distribution([r["uv"] for r in positions]),
                agreement_iou=stats([r["iou"] for r in positions if r["iou"] is not None]),
                first_to_last_datagram_ms=stats([r["network"] for r in sampled if "network" in r]),
                admitted_to_finish_ms=stats([r["compute"] for r in positions]),
                receiver_to_finish_ms=stats([r["total"] for r in positions]),
                first_packet_to_finish_ms=stats([r["network"]+r["total"] for r in positions if "network" in r]),
                physical=True,accuracy_verified=False,recorded_pixels=False)

def run(method,seconds,accelerate):
    require(5<=seconds<=900,"duration")
    binding,geom,grid=current()
    cam=measure.camera(geom)
    if accelerate:require(native.attach(),"native kernels not built")
    if method=="compiled":require(face_native.attach(),"compiled surface not built")
    root=RESULTS/("location_"+stamp())
    root.mkdir()
    print(root.name,flush=True)
    code=[Path(m.__file__).resolve() for m in (measure,anchored,visible,visible.p,mi,native)]+[Path(__file__)]
    if method=="compiled":code.extend([face_native.SOURCE,Path(face_native.__file__),face_native.MODULE])
    store(root/"trial.json",dict(method=method,seconds=seconds,binding=binding,native=sha(native.MODULE) if accelerate else None,
                                  sources={p.name:sha(p) for p in code}))
    records=[]
    obs=[]
    begin=time.perf_counter()
    with live(geom,grid,tap=True) as rx:
        while not rx.closed and time.perf_counter()-begin<seconds:
            obs.extend(rx.drain()[0])
            if not rx.dec.fifo:
                time.sleep(.0008)
                continue
            f=rx.dec.fifo.pop()
            rx.dec.fifo.clear()
            start=time.perf_counter()
            c=f["certificate"]
            proposal=measure.describe(f)["hw"]
            geom.identity(f)
            try:
                if method=="compiled":
                    result=face_native.localize(f["raw"],cam,proposal)
                elif method=="anchored":
                    result=anchored.localize(measure.planes(f),cam,proposal)
                elif method=="visible":
                    result=visible.estimate(measure.planes(f),cam,proposal)
                else:result=measure.solve(f,geom,method)
            except measure.NUMERIC as exc:result=dict(reason=str(exc))
            now=time.perf_counter()
            row=dict(frame=f["frame_id"],tick=c["tick"],reason=result.get("reason") or "no_result",
                     total=1.e3*(now-f["seconds"]),compute=1.e3*(now-start),proposal=proposal)
            if "transport_ms" in f:row.update(network=f["transport_ms"])
            if result.get("plane") and result["surface"]["found"]:
                q=result["surface"]
                row.update(xyz=q["xyz"],uv=q["uv"],projected=result["plane"]["observed"],
                           iou=result["plane"]["proposal_iou"])
            records.append(row)
    obs.extend(rx.drain()[0])
    dt=time.perf_counter()-begin
    require(obs and len(obs)==rx.dec.validated and not rx.failure,"no usable input")
    a=report(obs,records,dt,dict(counts=dict(rx.dec.counts),spool=rx.details(),failure=rx.failure))
    a["records"]=store(root/"stats.json",dict(observations=obs,results=records))
    store(root/"summary.json",a)
    for k in ("frames","rates","sampled","hits","hardware_candidates","hardware_detection_ms",
              "reasons","results_per_second","first_to_last_datagram_ms","receiver_to_finish_ms",
              "first_packet_to_finish_ms","agreement_iou","spans","seen_xyz"):
        print(k,a[k],flush=True)

if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("method",choices=("anchored","visible","live_fast","live_model","compiled"))
    cli.add_argument("--seconds",type=int,default=10)
    cli.add_argument("--native",action="store_true")
    a=cli.parse_args()
    run(a.method,a.seconds,a.native)
