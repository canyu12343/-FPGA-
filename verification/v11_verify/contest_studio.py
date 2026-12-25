"""PG200 live station with an explicitly selected, sealed local development review."""
import argparse
from contextlib import ExitStack
from http.client import HTTPConnection
import json
import os
from pathlib import Path
import sys
import time
import webbrowser

sys.path.insert(0, str(Path(__file__).resolve().parent))
for key in ["OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"]:
    os.environ[key] = "1"


def existing(port):
    con = HTTPConnection("127.0.0.1", port, timeout=.5)
    try:
        con.request("GET", "/about", headers={"X-OmniStereo": "studio-v11"})
        response = con.getresponse()
        data = json.loads(response.read(1024))
        if response.status == 200 and data.get("name") == "OmniStereo-Studio" and data["version"] == 1:
            return data
    except (OSError, ValueError, KeyError, AttributeError):
        return None
    finally:
        con.close()


def serve(port=18615, seconds=0, review=False, history=True, reader="direct", show=False, chart=False, prefer_reader=False):
    from dev_pixels import ROOT, RESULTS, cv2, sha, stamp, store, require
    from geometry_v11.studio import exposure_trigger, server, stream, motion_trial
    from studio_live import sources
    cv2.setNumThreads(1)
    if not 1024 <= port <= 65535 or seconds < 0:
        raise ValueError("Invalid port or duration")
    suffix = "?review=1" if review else ""
    prior = existing(port)
    if prior:
        require((review and prior["catalog"]) or (not review and prior["physical"] and
                (not history or prior["catalog"])), "Close the other station or select a different port")
        if show:
            webbrowser.open("http://127.0.0.1:"+str(port)+"/"+suffix)
            return
        raise RuntimeError("Station already running")
    ledger = None
    if history or review:
        from guide_history import Catalog
        ledger = Catalog()
    pipe = desk = destination = receiver = trial = None
    with ExitStack() as stack:
        if not review:
            from live_binding import current
            from geometry_v11 import isolated_input
            binding, geom, grid = current()
            if geom.wire.epoch == 99:
                from geometry_v11.quality import cloud_input as isolated_input
                isolated_input.versions(reader)
            destination = RESULTS/("contest_"+stamp())
            destination.mkdir()
            extra = [Path(__file__), Path(__file__).with_name("studio_history.py"),
                     Path(__file__).with_name("studio_archive.py"),
                     Path(__file__).with_name("studio_batch.py"),
                     Path(__file__).with_name("review_history.py"),
                     Path(__file__).with_name("contact_history.py"),
                     Path(__file__).with_name("guide_history.py"),
                     Path(__file__).with_name("ground_history.py"),
                     server.HERE/"ground_link.py"]
            if prefer_reader:extra.append(Path(__file__).with_name("reader_budget.py"))
            extra.extend((ROOT/"software/host_pc/geometry_v11/joint").glob("*.py"))
            extra.extend((ROOT/"software/host_pc/geometry_v11/quality").glob("*.py"))
            if geom.wire.epoch == 99:
                extra.append(ROOT/"software/host_pc/geometry_v11/quality/cloud_verify.cpp")
                from geometry_v11.studio import cargo_points
                extra.append(cargo_points.SOURCE)
                if cargo_points.connect():
                    extra.extend([cargo_points.SO, cargo_points.TAG])
            extra += [server.HERE/name for name, _ in server.ASSETS.values()]
            version = sources()
            version.update({p.relative_to(ROOT).as_posix(): sha(p) for p in extra})
            store(destination/"start.json", dict(binding=binding, files=version, reader=reader,
                                                 seconds=seconds, history=history, chart=chart, prefer_reader=prefer_reader))
            print(destination.name, flush=True)
            opened = isolated_input.live(geom, grid, reader=reader)
            if prefer_reader:
                from reader_budget import preferred
                opened=preferred(opened)
            receiver = stack.enter_context(opened)
            trial = motion_trial.MotionTrial()
            pipe = stack.enter_context(stream.Stream(receiver, geom, observer=trial.observe,
                                                     automatic=True, diagnostics=True, chart=chart))
            desk = exposure_trigger.Trigger(pipe)
            stack.callback(desk.close)
        srv = stack.enter_context(server.Server(pipe, desk, ledger, port, trial=trial))
        # Begin once in the explicit offline process. Never compete with
        # an active camera receiver during hardware startup.
        if review:
            ledger.index()
        print(srv.origin+"/"+suffix, flush=True)
        if show:
            webbrowser.open(srv.origin+"/"+suffix)
        start = previous = time.perf_counter()
        try:
            while not receiver or (not receiver.closed and not pipe.fault):
                srv.handle_request()
                now = time.perf_counter()
                if seconds and now-start >= seconds:
                    break
                if destination and (destination/"stop").exists():
                    break
                if receiver and now-previous >= 45:
                    previous = now
                    print("frames", receiver.dec.validated, "solved", dict(pipe.rates.totals),
                          "reports", dict(desk.counts), flush=True)
        except KeyboardInterrupt:
            pass
    if receiver:
        pipe.rates.ingest(receiver.drain()[0])
        data = pipe.rates.report()
        store(destination/"summary.json", dict(data, wire=dict(receiver.dec.counts),
            receiver=receiver.details(), complete=receiver.dec.validated, replies=pipe.sent,
            solids=pipe.auto.report(), optical=dict(pipe.optical.stats), motion=trial.reports(),
            surface=pipe.marker.report() if pipe.marker else None,
            failure=receiver.failure or pipe.fault, observations=dict(desk.counts),
            stored_images=False, accuracy_verified=False, chart=pipe.chart, prefer_reader=prefer_reader))
        require(not receiver.failure and not pipe.fault, "verification stopped")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", type=int, default=18615)
    p.add_argument("--seconds", type=int, default=0)
    p.add_argument("--open", action="store_true", dest="show")
    p.add_argument("--review", action="store_true", help="Development review only. Does not open UDP.")
    p.add_argument("--live-only", action="store_false", dest="history", help="Disable the replay endpoints.")
    p.add_argument("--reader", choices=("direct", "wide", "iocp"), default="direct")
    p.add_argument("--chart", action="store_true", help="E99 asynchronous surface discovery")
    p.add_argument("--prefer-reader", action="store_true", help="above normal for this Windows UDP child only")
    opts = p.parse_args()
    if opts.review and not opts.history:
        p.error("Choose review or live-only")
    serve(**vars(opts))
