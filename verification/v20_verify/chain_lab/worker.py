"""Private child of lab.py. Only scalar diagnostics leave this process."""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import secrets
import subprocess
import sys
from threading import Event, Thread
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(1, str(HERE.parents[1]/"v19_verify"))


def assets(srv):
    # Rebind the source in isolated response bodies only. The test HTTP server
    # never declares physical input and never serves a hardware-origin frame.
    for name in ("/studio.js", "/location-proof.js", "/frame-packet.js",
                 "/xyz.js", "/packing.js", "/browser-fast.js", "/parcel-desk.js"):
        mime, blob = srv.assets[name]
        if b"'hardware'" not in blob:
            raise ValueError("unknown source discriminator: "+name)
        text = blob.decode("utf-8").replace("'hardware'", "'generated'")
        if name == "/studio.js":
            text = text.replace("OmniStereo-Studio", "Synthetic-Motion-Test")
            text = text.replace("client.physical", "client.simulated").replace(
                "client?.physical", "client?.simulated").replace("真板在线", "合成测试")
            # Synchronous, scalar observations. Never schedule, cancel or gate a read.
            for old, new in (
                ("if(packet.m.live)packet.perf=[head,ready,when()];",
                 "if(packet.m.live){packet.perf=[head,ready,when()];"
                 "window.__chain.decode.push([packet.m.frame.id,packet.m.frame.crc,...packet.perf])}"),
                ("   g.putImageData(image,0,0);",
                 "   g.putImageData(image,0,0);"
                 "if(view==='depth')window.__chain.blit(m,d,rgba,heatMap.lut);"),
                ("draw();Space.show(shown);",
                 "window.__chain.a=when();draw();window.__chain.b=when();"
                 "Space.show(shown);window.__chain.c=when();"),
                ("drawRelay?.painted(read,packet,next,entered);",
                 "drawRelay?.painted(read,packet,next,entered);"
                 "window.__chain.paint.push([packet.m.frame.id,packet.m.frame.crc,"
                 "entered,when(),window.__chain.a,window.__chain.b,window.__chain.c]);"),
            ):
                if text.count(old) != 1:
                    raise ValueError("studio observation site changed: "+old)
                text = text.replace(old, new)
        srv.assets[name] = mime, text.encode("utf-8")


@contextmanager
def serve(pipe):
    from exercise_motion import SimWeb, server

    class LabWeb(SimWeb):
        def send(self, data, raw=None):
            if isinstance(data, dict) and data.get("name") == "Synthetic-Motion-Test":
                data = dict(data, draw_relay=self.server.draw_relay)
            return super().send(data, raw)

        def send_split(self, meta, pair, *, slab=False):
            sent = super().send_split(meta, pair, slab=slab)
            if sent:
                pipe.written.append((time.perf_counter(), meta["frame"]["id"]))
            return sent

    with server.Server(pipe, None, None, port=0) as srv:
        srv.RequestHandlerClass = LabWeb
        srv.test_key = secrets.token_hex(24)
        srv.source_done = Event()
        assets(srv)
        thread = Thread(target=srv.serve_forever, args=(.05,), daemon=True)
        thread.start()
        try:
            yield srv
        finally:
            srv.shutdown()
            thread.join(2)


def pump(source, pipe, client, seconds):
    from exercise_chain import PERIOD, require
    labels = {}
    kinds = set()
    epoch = time.perf_counter()+.1
    start = epoch+1.5
    end = start+seconds
    seq = 1
    # Use absolute deadlines. A stalled producer skips elapsed slots instead
    # of injecting a burst. The original slot numbers and tick gaps survive.
    while True:
        now = time.perf_counter()
        seq = max(seq, 1+int((now-epoch)/PERIOD))
        due = epoch+(seq-1)*PERIOD
        if due >= end+.25:
            break
        require(not pipe.fault and client.poll() is None, "stream or client stopped")
        stamp = source.prepare(seq)
        prepared = time.perf_counter()
        if prepared < due:
            time.sleep(due-prepared)
        if time.perf_counter() >= due+PERIOD:
            seq += 1
            continue
        when = source.emit(seq)
        require(stamp[2:] not in kinds, "repeated Q6 probe pattern")
        kinds.add(stamp[2:])
        labels[seq] = (when, due, (prepared-now)*1000, *stamp)
        seq += 1
    return start, end, labels


def trial(opts):
    from generated import Source
    from exercise_chain import Stream, Profile, TICK, require
    from chain_score import report, transport

    class LabStream(Stream):
        def head(self, *args, **kwargs):
            meta, body = super().head(*args, **kwargs)
            if meta is None:
                return None, body
            if body is not None:
                require(isinstance(body, tuple), "split E99 required")
                self.chosen.append((time.perf_counter(), meta["frame"]["id"]))
            return dict(meta, origin="generated"), body

    source = Source(opts["eyes"])
    engine = source.engine
    prof = Profile()
    prof.begin = time.perf_counter()
    pipe = LabStream(engine.view, engine.geom, automatic=True, diagnostics=True, chart=True,
                     registration_grid=engine.grid, refinement="refine", split_surface=True,
                     profiler=prof)
    pipe.chosen, pipe.written = [], []
    with pipe, serve(pipe) as srv:
        config = dict(port=srv.server_port, nonce=srv.test_key, probes=source.probes,
                      relay=opts["relay"], slab=opts["slab"], seconds=opts["seconds"])
        cmd = (["node","--max-old-space-size=48","--max-semi-space-size=1",str(HERE/"transport.cjs")]
               if opts["verify_only"] else ["node", str(HERE/"edge.cjs")])
        client = subprocess.Popen(cmd, cwd=HERE, stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, creationflags=subprocess.CREATE_NO_WINDOW)
        try:
            client.stdin.write(json.dumps(config).encode("ascii")+b"\n")
            client.stdin.flush()
            require(client.stdout.readline().strip() == b"READY", "isolated client failed to start")
            start, end, labels = pump(source, pipe, client, opts["seconds"])
            srv.source_done.set()
            body, _ = client.communicate(b"DONE\n", timeout=20)
            require(client.returncode == 0, "isolated client failed")
            page = json.loads(body)
        finally:
            if client.poll() is None:
                client.kill()
            client.wait(timeout=5)
            client.stdout.close()
            if not client.stdin.closed:
                client.stdin.close()
    prof.end = time.perf_counter()
    require(engine.view.dec.validated == len(labels) == len(prof.rx)
            and engine.rx.delivery.relay_loss == 0, "input validation or delivery loss")
    if opts["verify_only"]:
        return transport(start, end, labels, prof, pipe, page, opts, tick=TICK)
    return report(start, end, labels, prof, pipe, page, opts)


if __name__ == "__main__":
    if os.name != "nt" or sys.stdin.isatty():
        raise SystemExit("use lab.py --run")
    options = json.loads(sys.stdin.buffer.readline())
    if (options.get("run") is not True or not 10 <= options["seconds"] <= 120
            or options["relay"] not in ("0", "watch", "1")
            or os.environ.get("PG200_DRAW_RELAY") != options["relay"]):
        raise SystemExit("invalid supervisor settings")
    print(json.dumps(trial(options), allow_nan=False, separators=(",", ":")), flush=True)
