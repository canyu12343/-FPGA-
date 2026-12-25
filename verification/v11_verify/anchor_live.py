"""Same-exposure E98 projection audit. Numerical observations only, local."""
import argparse
from collections import Counter
import os
from pathlib import Path
import sys
import time
import zlib
sys.path.insert(0,str(Path(__file__).resolve().parent))
for var in ("OPENBLAS_NUM_THREADS","OMP_NUM_THREADS","MKL_NUM_THREADS"):
    os.environ[var]="1"
from dev_pixels import cv2,RESULTS,stamp,store,sha,ROOT,np,require
import transport_trial as tr
import live_binding as lb
from geometry_v11 import isolated_input,measure
from geometry_v11.quality import registration
from geometry_v11.studio.stream import Stream,quantiles
from studio_endurance import versions


def version():
    extra = [Path(__file__),Path(registration.__file__)]
    return dict(versions(),**{k.relative_to(ROOT).as_posix():sha(k) for k in extra})


def run(seconds,interface):
    require(5<=seconds<=600, "5..600 s")
    cv2.setNumThreads(1)
    tr.Cable(interface).read()
    binding,geom,grid = lb.current()
    stamp0 = version()
    out = RESULTS/("anchor_"+stamp())
    out.mkdir()
    print(out.name,flush=True)
    store(out/"begin.json",dict(source=stamp0,seconds=seconds,hardware=binding))
    counts = Counter()
    events = []
    def read(gen, ring, meta):
        raw = ring[-1]
        f = meta["frame"]
        require(gen==meta["rx_generation"] and f["id"]==raw["frame_id"] and
                f["crc"]==zlib.crc32(raw["raw"]) and f["epoch"]==98 and
                meta.get("confidence_layout")=="axes_r4_q6_v11","wrong exposure or version")
        counts["analysed"] += 1
        counts["protocol_ok"] += int(bool(meta["loc_ok"]))
        counts["ccl"] += int(meta["hw"] is not None)
        counts["solid"] += int("box" in meta["solid"])
        if not meta["tracking"].get("plane"):
            return
        counts["patch"] += 1
        require(meta["loc_ok"] and not meta["loc_error"],"chip identity missing")
        if meta["hw"] is None:
            # loc_ok certifies the record, including an empty record.
            counts["face_without_ccl"] += 1
            return
        a = meta["tracking"]["plane"]
        _,_,q,c = measure.planes(raw)
        metrics = registration.compare(meta["cam"],meta["hw"],a,q,c,axial=True)
        counts["inside"] += int(metrics["inside_both"])
        counts["direct"] += int(metrics["direct_q6"] is not None)
        counts["local"] += int(metrics["local_count"]>=8)
        counts["local_consistent"] += int(metrics["local_count"]>=8 and metrics["local_median_px"]<.5)
        counts["coincident"] += int(metrics["inside_both"] and metrics["equivalent_error_px"]<.5)
        events.append(dict(metrics,frame=f,hw=meta["hw"],xyz=a["xyz"],observed=a["observed"],
                           method=meta["tracking"]["mode"],rx_generation=gen))
    with isolated_input.live(geom,grid,decoder=tr.Gaps) as rx:
        with Stream(rx,geom,read,automatic=True,diagnostics=True) as station:
            tic=time.perf_counter()
            check=tic+30.
            while time.perf_counter()-tic < seconds and not rx.closed and not station.fault:
                time.sleep(.05)
                if time.perf_counter()>=check:
                    print("live",dict(counts),flush=True)
                    check+=30.
    current = version()
    meta = station.rates.report()
    require(not station.fault and not rx.failure and meta["valid_interval"] and
            meta["totals"]["analysed"]==counts["analysed"] and stamp0==current and
            counts["analysed"]>0 and
            len(events)+counts["face_without_ccl"]==counts["patch"],"broken interval")
    keys=["iou","signed_to_plane_mm","equivalent_error_px","delta_xyz_mm","chip_uv","face_uv",
          "local_count","local_median_px","observed","xyz"]
    summary={k:quantiles([q[k] for q in events if q[k] is not None]) for k in keys}
    summary["abs_to_plane_mm"]=quantiles([abs(x["signed_to_plane_mm"]) for x in events])
    summary["abs_local_supported_px"]=quantiles([x["local_median_px"] for x in events if x["local_count"]>=8])
    proof=store(out/"observations.json",events)
    final=dict(summary=summary,station=meta,shapes=station.auto.report(),counts=dict(counts),
               rows_sha=proof,source=current,accuracy_verified=False,stored_images=False,
               paired=True,independent_ground_truth=False)
    print(out.name,store(out/"summary.json",final))
    print("counts",dict(counts))
    for k in ("iou","abs_to_plane_mm","equivalent_error_px","abs_local_supported_px","delta_xyz_mm"):
        print(k,summary[k].get("median"),summary[k].get("p95"))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--seconds",type=int,default=90)
    parser.add_argument("--interface",type=int,required=True)
    args=parser.parse_args()
    run(args.seconds,args.interface)
