"""Headless physical station, direct cable, no payloads logged or sent anywhere."""
import argparse
from collections import Counter
import os
from pathlib import Path
import sys
import threading
import time
import zlib
sys.path.insert(0, str(Path(__file__).resolve().parent))
for var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[var] = "1"


def versions():
    from dev_pixels import ROOT, sha
    from studio_live import sources
    import transport_stats
    v = sources()
    files = [Path(__file__), Path(__file__).with_name("transport_trial.py"), Path(transport_stats.__file__)]
    files.extend((ROOT/"software/host_pc/geometry_v11/joint").glob("*.py"))
    v.update({f.relative_to(ROOT).as_posix(): sha(f) for f in files})
    return v


def run(seconds, index):
    from dev_pixels import cv2, RESULTS, store, stamp, require
    import transport_trial as tr
    import live_binding as lb
    from geometry_v11 import isolated_input, dashboard
    from geometry_v11.studio.stream import Stream, quantiles
    cv2.setNumThreads(1)
    require(15 <= seconds <= 540, "15..540 s")
    require(Path(tr.__file__).resolve() == Path(__file__).with_name("transport_trial.py"), "wrong monitor")
    tr.Cable(index).read()
    binding, geom, grid = lb.current()
    run = RESULTS/("endurance_"+stamp())
    run.mkdir()
    pre = versions()
    store(run/"start.json", dict(source=pre, seconds=seconds, binding=binding, reader="direct"))
    print(run.name, flush=True)
    hints = Counter()
    checks_y = {}
    angles, frames, checks, timing = [], [], Counter(), []
    samples, errors, done = [], [], threading.Event()
    monitor = threading.Thread(target=tr.sample, args=(index,samples,done,errors), daemon=True)

    def observe(_, ring, meta):
        f = meta["frame"]
        optical = meta.get("optical")
        if optical:
            require(0 <= optical["lag_ms"] <= 1300, "stale optics")
            if optical["status"]=="sample":
                checks_y[optical["id"], optical["crc"]] = [optical[k] for k in
                    ("features","pairs","cells","median_px","p90_px","signed_px")]
        plane = meta["tracking"].get("plane")
        guide = meta["tracking"].get("view")
        if guide:
            hints[guide["away"] or "observe"] += 1
            hints["both" if guide["common"] else "hidden"] += 1
            angles.append([guide["angle_deg"], guide["side"]["margin_mm"], guide["end"]["margin_mm"]])
        xyz = "box" in meta["solid"]
        require(f["id"] == ring[-1]["frame_id"] and f["crc"] == ring[-1]["crc32"], "identity")
        if xyz:
            require(meta["solid"]["frame"] == f["id"] and meta["solid"]["crc"] == f["crc"], "stale volume")
        frames.append((f["id"], int(f["tick"]), bool(plane), xyz, meta["age_ms"], meta["process_ms"]))

    monitor.start()
    try:
        with isolated_input.live(geom, grid, decoder=tr.Gaps) as rx:
            with Stream(rx,geom,observe,automatic=True,diagnostics=True) as pipe:
                start = time.perf_counter()
                next_time = start+15.
                key = ""
                while time.perf_counter()-start < seconds and not rx.closed and not pipe.fault:
                    meta, raw = pipe.head(key)
                    if raw:
                        require(len(raw)==640*480*7 and zlib.crc32(raw)==meta["frame"]["crc"], "CRC")
                        dashboard.encode(meta)
                        checks["published"] += 1
                        checks["face"] += int(meta["tracking"]["stable"])
                        checks["shape"] += int("box" in meta["solid"])
                        key = meta["key"]
                    elif meta is not None:
                        time.sleep(.005)
                    now = time.perf_counter()
                    if now >= next_time:
                        timing.append(dict(elapsed=now-start, totals=dict(pipe.rates.totals), verified=dict(checks)))
                        next_time += 15.
                        if len(timing)%4 == 0:
                            print("elapsed",round(now-start,2),checks,flush=True)
        pipe.rates.ingest(rx.drain()[0])
    finally:
        done.set()
        monitor.join(5.)
    require(not errors and not monitor.is_alive(), "driver monitoring")
    audit = tr.report(rx.dec, samples)
    cert = store(run/"wire.json",dict(partial=rx.dec.partial,gaps=rx.dec.gaps,samples=samples,
                                      observed=frames, intervals=timing))
    result = dict(station=pipe.rates.report(), driver=audit, receiver=rx.details(), proof=cert,
                  output=dict(checks), guidance=dict(hints), angles=quantiles(angles),
                  optical=dict(pipe.optical.stats),
                  features_pairs_cells_median_p90_signed_px=quantiles(list(checks_y.values())),
                  shapes=pipe.auto.report(), decoder=dict(rx.dec.counts), valid_sources=versions()==pre,
                  failure=rx.failure or pipe.fault, stored_images=False, accuracy_verified=False)
    print(run.name,store(run/"summary.json", result))
    print("90% interval and median", result["angles"])
    print("wire",audit["observed"],audit["expected"],audit["rx_hz"],audit["counters"])
    print("application", result["station"]["totals"],checks,hints)
    require(result["valid_sources"] and not result["failure"] and
            result["station"]["totals"]["received"]==audit["observed"] and
            result["station"]["expected"]==audit["expected"] and
            result["station"]["valid_interval"] and checks["published"] > 0, "incomplete test")


if __name__ == "__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--seconds", type=int, default=180)
    ap.add_argument("--interface", type=int, required=True)
    args=ap.parse_args()
    run(args.seconds, args.interface)
