"""Live competition instrumentation. Numerical results only, no replay or camera files."""
import argparse
import os
import time
from collections import Counter
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
for key in ["OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"]:
    os.environ[key] = "1"


def sources():
    from dev_pixels import ROOT, sha
    paths = [Path(__file__), Path(__file__).with_name("live_binding.py")]
    package = ROOT/"software/host_pc/geometry_v11"
    for folder in [package, package/"studio", package/"field_lab"]:
        paths.extend(folder.glob("*.py"))
    from geometry_v11.optics import native
    paths.extend((package/"optics").glob("*.py"))
    paths.append(native.SOURCE)
    if native.connect():
        paths.extend([native.SO, native.TAG])
    return {v.relative_to(ROOT).as_posix(): sha(v) for v in paths}


def run(seconds, reader):
    from dev_pixels import RESULTS, cv2, stamp, store, require
    from live_binding import current
    from geometry_v11 import isolated_input, dashboard
    from geometry_v11.studio.stream import Stream
    import zlib
    cv2.setNumThreads(1)
    proof, geom, grid = current()
    target = RESULTS/("studio_"+stamp())
    target.mkdir()
    version = sources()
    store(target/"start.json", dict(binding=proof, seconds=seconds, reader=reader, source=version))
    print(target.name, flush=True)
    delivered = Counter()
    with isolated_input.live(geom, grid, reader=reader) as rx:
        with Stream(rx, geom) as pipe:
            t0 = prev = time.perf_counter()
            key = ""
            while time.perf_counter()-t0 < seconds and not rx.closed and not pipe.fault:
                meta, raw = pipe.head(key)
                if raw:
                    require(len(raw) == 640*480*7 and zlib.crc32(raw) == meta["frame"]["crc"], "crossed frame")
                    dashboard.encode(meta)
                    key = meta["key"]
                    delivered.update(complete=1, plane=int(meta["tracking"]["stable"]))
                elif meta is not None:
                    time.sleep(.010)
                now = time.perf_counter()
                if now-prev >= 20:
                    prev = now
                    print(round(now-t0, 1), dict(pipe.rates.totals), flush=True)
    pipe.rates.ingest(rx.drain()[0])
    data = pipe.rates.report()
    current_version = sources()
    # Only the files loaded by this test participate in code drift detection.
    selected = [k for k in version if "/studio/" not in k or
                k.endswith(("/tracking.py", "/stream.py", "/__init__.py"))]
    changed = [k for k in selected if current_version.get(k) != version[k]]
    data.update(wire=dict(rx.dec.counts), complete=rx.dec.validated, serviced=dict(delivered),
                input=rx.details(), changed=changed, failure=rx.failure or pipe.fault,
                physical=True, stored_images=False, accuracy_verified=False)
    print(target.name, store(target/"numeric.json", data), flush=True)
    print({k: data.get(k) for k in ("totals", "expected", "hardware_hz", "rx_hz", "processor_hz",
          "face_hz", "longest_continuous_faces", "face_horizontal_vertical_xyz_sigma", "reasons")})
    require(not data["failure"] and not changed and delivered["complete"] > 0, "incomplete or code changed")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--seconds", type=int, choices=range(5, 3601), default=60, metavar="N")
    p.add_argument("--reader", choices=["direct", "wide", "iocp"], default="direct")
    a = p.parse_args()
    run(a.seconds, a.reader)
