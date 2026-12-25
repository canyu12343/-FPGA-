"""Paired planar agreement within one real datagram stream, scalar output only."""
import argparse
import re
import queue
import threading
import time
import zlib
from collections import Counter
from pathlib import Path
import os
for env in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
    os.environ[env] = "1"
from dev_pixels import ROOT, RESULTS, require, np, cv2, store, get, sha, stamp
import live_binding as lb
from udp_contest_v9 import DTYPE, reliable
from geometry_v11 import panels, isolated_input, support_profile, measure
from geometry_v11.studio.stream import Stream, quantiles


def certified(source):
    if not source:
        return lb.current()
    require(re.fullmatch(r"optics_\d{8}_\d{6}_\d{6}", source), "not an instrument receipt")
    d = RESULTS/source
    require(d.resolve() == d, "unexpected receipt path")
    check, timing = get(d/"summary.json"), get(d/"timing.json")
    binding, geom, grid = lb.decode(check["binding"]["wired"])
    require(binding == check["binding"] and check["hardware_matches"] and
            check["hardware_errors"] == {} and check["matched"] == check["validated"] >= 120
            and check["timing"] == sha(d/"timing.json") and timing["evidence"] == sha(d/"numeric.json"),
            "uncertified instrument epoch")
    return binding, geom, grid


def metrics(q, c, face, cam, epoch):
    axes = support_profile.reference(q, c)
    if epoch == 98:
        require(np.array_equal(axes, c & 1), "incorrect E98 support")
    else:
        require(epoch == 97 and np.array_equal(c, support_profile.original(q, c)), "wrong E97 flags")
    valid = reliable(q, c) & ((c & 192) == 192)
    # The face is measured once from the untouched flags. Comparing the same
    # pixels selected by different masks is a repeatability test, not truth.
    total = dict(axes=int(axes.sum()), strong=int(valid.sum()), intersection=int((valid & axes).sum()))
    if face is None:
        return total
    xy = np.asarray(face["left"])
    canvas = np.zeros(q.shape, "u1")
    cv2.fillConvexPoly(canvas, np.rint(xy*16).astype("i"), 1, shift=4)
    region = cv2.erode(canvas, np.ones((17,17), "u1"), borderValue=0).astype(bool)
    y, x = np.nonzero(region & valid)
    if len(y) < 48:
        return total
    pt = np.asarray(face["corners"])
    normal = panels.unit(np.cross(pt[1]-pt[0], pt[3]-pt[0]))
    offset = normal@pt[0]
    if abs(offset) <= 1.:
        return total
    ray = panels.rays(np.c_[x, y], cam)
    predicted = cam["d_cx"]+(cam["fx"]*cam["baseline_mm"]/offset)*(ray@normal)
    errors = abs(q[y, x].astype(float)/64.-predicted)
    total.update(region=int(region.sum()), measured=face["observed"]+face["xyz"])
    for name, ids in (("base", np.ones(len(y), bool)), ("axis", axes[y, x])):
        d = errors[ids]
        total[name] = dict(valid=int(len(d)), abs_px=float(d.sum()), bad1=int((d > 1.).sum()),
                           squared_px=float(d@d))
    return total


class Audit:
    """Bounded, independent consumer. Skipped frames stay in the denominator."""
    def __init__(self, geom, every):
        self.cam = measure.camera(geom)
        self.epoch = geom.wire.epoch
        self.pending = queue.Queue(3)
        self.every = every
        self.unique = set()
        self.counts = Counter()
        self.rows = []
        self.error = ""
        self.worker = threading.Thread(target=self.run, daemon=True)

    def offer(self, _, ring, meta):
        item = ring[-1]
        self.counts["seen"] += 1
        if self.counts["seen"] % self.every:
            return
        try:
            self.pending.put_nowait((meta["frame"]["id"], meta["frame"]["crc"], item["raw"],
                                     meta["tracking"].get("plane") if meta["tracking"]["stable"] else None))
        except queue.Full:
            self.counts["skipped"] += 1

    def run(self):
        try:
            while True:
                item = self.pending.get()
                if item is None:
                    break
                frame, crc, raw, face = item
                require(zlib.crc32(raw) == crc and len(raw) == 640*480*7, "identity fault")
                require(frame not in self.unique, "duplicate")
                self.unique.add(frame)
                pixels = np.frombuffer(raw, DTYPE).reshape(480,640)
                row = metrics(pixels["disp_q"], pixels["conf"], face, self.cam, self.epoch)
                self.rows.append(dict(frame=frame, crc=crc, **row))
        except Exception as exc:
            self.error = type(exc).__name__+" "+str(exc)[:100]

    def close(self):
        if self.worker.is_alive():
            self.pending.put(None, timeout=5.)
        self.worker.join(8.)
        require(not self.worker.is_alive() and not self.error, self.error or "stalled auditor")


def summary(rows):
    active = [r for r in rows if "region" in r]
    pixels = sum(row["region"] for row in active)
    output = dict(checked=len(rows), planes=len(active), interior=pixels,
                  axes_pct=quantiles([r["axes"]/3072 for r in rows]),
                  pose=quantiles([r["measured"] for r in active]))
    for name in ("base", "axis"):
        n = sum(row[name]["valid"] for row in active)
        if n:
            output[name] = dict(n=n, coverage_pct=100.*n/pixels,
                                mean_residual_px=sum(r[name]["abs_px"] for r in active)/n,
                                rms_px=(sum(r[name]["squared_px"] for r in active)/n)**.5,
                                over_one_px_pct=100.*sum(r[name]["bad1"] for r in active)/n)
    return output


def sources():
    pkg = ROOT/"software/host_pc/geometry_v11"
    files = [Path(__file__), Path(lb.__file__), Path(support_profile.__file__), Path(isolated_input.__file__)]
    files.extend(pkg/"studio"/k for k in ("stream.py", "tracking.py"))
    return {p.relative_to(ROOT).as_posix(): sha(p) for p in files}


def run(source, seconds, every, reader):
    cv2.setNumThreads(1)
    binding, geom, grid = certified(source)
    output = RESULTS/("axis_live_"+stamp())
    output.mkdir()
    software = sources()
    store(output/"start.json", dict(source=source, binding=binding, software=software,
                                    seconds=seconds, every=every, reader=reader))
    print(output.name, "E", binding["epoch"], flush=True)
    audit = Audit(geom, every)
    audit.worker.start()
    try:
        with isolated_input.live(geom, grid, reader=reader) as rx:
            with Stream(rx, geom, audit.offer) as pipe:
                start = time.perf_counter()
                while time.perf_counter()-start < seconds and not rx.closed and not pipe.fault and not audit.error:
                    time.sleep(.04)
        pipe.rates.ingest(rx.drain()[0])
    finally:
        audit.close()
    details = store(output/"numeric.json", dict(rows=audit.rows))
    result = dict(binding=binding, run=pipe.rates.report(), paired=summary(audit.rows),
                  onboard=geom.wire.epoch == 98, fault=pipe.fault or rx.failure,
                  wire=dict(rx.dec.counts), counts=dict(audit.counts), digest=details,
                  stable_source=sources() == software, stored_images=False, accuracy_verified=False)
    digest = store(output/"summary.json", result)
    print(output.name, digest, result["run"]["totals"], result["counts"])
    print(result["paired"])
    require(not result["fault"] and result["stable_source"] and len(audit.rows) >= 60, "incomplete observation")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--source", default="")
    p.add_argument("--seconds", type=int, choices=range(15, 301), default=60, metavar="S")
    p.add_argument("--every", type=int, choices=(1, 2, 3, 4, 5, 6), default=3)
    p.add_argument("--reader", choices=("direct", "wide", "iocp"), default="direct")
    args = p.parse_args()
    run(args.source, args.seconds, args.every, args.reader)
