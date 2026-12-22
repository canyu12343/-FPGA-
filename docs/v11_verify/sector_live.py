"""Numerical diagnostics on an already wired optical device. No raw images leave RAM."""
from live_binding import current,RESULTS,store,Path,time,stamp,require,np,sha
from geometry_v11 import measure as m,sector_study as study,isolated_input
from collections import Counter
import argparse


def describe(frame,geom):
    q,c=frame["disp_q"],frame["conf"]
    geom.identity(frame)
    measured=frame["certificate"]
    pred=study.compare(q,c,m.camera(geom))
    require(pred["levels"]["osc9"]==dict(sectors=measured["sectors"],severity=measured["global_alert"])
              and q.size-pred["pixels"][0]==measured["excluded"],"OSC9 mismatch")
    near=[]
    for mask in study.masks(q,c):
        codes=q[mask]
        near.append(np.percentile(codes,[25,50,95,99,99.9,100]).tolist() if len(codes) else None)
    return dict(frame=m.identity(frame),ready=not m.describe(frame)["dim"],
            reported_peak=[measured[x] for x in ("max_q","max_x","max_y")],percentiles=near,**pred)


def run(seconds):
    binding,geom,grid=current()
    require(10<=seconds<=90 and binding["epoch"] in (95,96,97),"expected E95, E96 or E97")
    root=RESULTS/("sector_"+stamp())
    root.mkdir()
    print(root.name,flush=True)
    pin={p.name:sha(p) for p in (Path(__file__),Path(study.__file__),Path(m.__file__))}
    readings=[]
    with isolated_input.live(geom,grid) as rx:
        start=time.perf_counter()
        sequence=None
        while time.perf_counter()-start<seconds and not rx.closed:
            _,seq,_,_=rx.read(time.perf_counter())
            if not seq or seq[-1]["frame_id"]==sequence:
                time.sleep(.002)
                continue
            frame=seq[-1]
            sequence=frame["frame_id"]
            readings.append(describe(frame,geom))
    h=store(root/"trials.json",readings)
    require(not rx.failure and readings,"no optical frames")
    aggregate={}
    for method in study.METHODS:
        obs=[r["levels"][method] for r in readings]
        dist=dict(global_counts=Counter(r["severity"] for r in obs),sector_counts=Counter(
                    tuple(r["sectors"]) for r in obs))
        print(method,dist["global_counts"],dist["sector_counts"].most_common(2),flush=True)
        aggregate[method]=dict(global_counts=dist["global_counts"],
                    sector_counts=dist["sector_counts"].most_common())
    summary=dict(frames=rx.dec.validated,observations=len(readings),physical=True,truth=False,
             epoch=binding["epoch"],summary=aggregate,trial_sha=h,files=pin,
             sample_peak=np.median([r["percentiles"] for r in readings if all(r["percentiles"])],axis=0).tolist()
                if any(all(r["percentiles"]) for r in readings) else [],
             median_coverage=np.median([r["pixels"] for r in readings],axis=0).tolist(),
             well_lit=sum(r["ready"] for r in readings),reader=rx.details())
    print("NUMERIC",summary["observations"],summary["frames"],store(root/"summary.json",summary))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--seconds",type=int,default=20)
    run(p.parse_args().seconds)
