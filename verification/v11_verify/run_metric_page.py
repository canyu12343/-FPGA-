"""Launch a bounded local E99 session. Only the application summary and numeric diagnostics persist."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import threading
import json
from pathlib import Path
import re
import subprocess
import sys
import time
import contest_studio as studio
from dev_pixels import RESULTS, require


@contextmanager
def prepared(port,seconds,creation,operator=False):
    """Finish headless browser setup before the first camera packet.

    Keep the local-only route and validation exactly as in a cold visit.
    Stream individual counters so even an overloaded run has receipts.
    """
    args=["node",str(Path(__file__).with_name("test_metric_page.cjs")),
          str(port),str(seconds),"--preflight"]
    if operator:args.append("--operator")
    with subprocess.Popen(args,creationflags=creation,stdin=subprocess.PIPE,
                  stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                  encoding="utf8",errors="replace") as probe:
        ready=threading.Event()
        def pump():
            for line in probe.stdout:
                if line.strip()=="LOCAL_CHECK_READY":ready.set()
                print(line.rstrip(),flush=True)
        report=threading.Thread(target=pump,daemon=True)
        report.start()
        try:
            until=time.monotonic()+130.
            while not ready.wait(.25):
                require(probe.poll() is None and time.monotonic()<until,"preflight failed")
            yield probe
        finally:
            if not probe.stdin.closed:probe.stdin.close()
            try:probe.wait(timeout=12.)
            except subprocess.TimeoutExpired:
                probe.terminate()
                probe.wait(timeout=12.)
            report.join(timeout=5.)


def run(port, seconds, chart, operator=False, reader="direct", prefer_reader=False):
    require(1024 <= port <= 65535 and 2 <= seconds <= 180, "port or window")
    require(studio.existing(port) is None, "port in use")
    folder = None
    creation = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    args = [sys.executable, "-s", "-B", "-X", "utf8", "-u", studio.__file__, "--live-only",
            "--port", str(port), "--reader", reader, "--seconds", str(6 * seconds + 155)]
    if chart:
        args.append("--chart")
    if prefer_reader:args.append("--prefer-reader")
    with prepared(port,seconds,creation,operator) as probe, subprocess.Popen(
                          args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          encoding="utf8", errors="replace", creationflags=creation) as child:
        def messages():
            nonlocal folder
            for line in child.stdout:
                if re.fullmatch(r"contest_\d{8}_\d{6}_\d{6}", line.strip()):
                    folder = RESULTS / line.strip()
                print(line.rstrip(), flush=True)
        with ThreadPoolExecutor(1) as pool:
            watch = pool.submit(messages)
            try:
                until = time.monotonic() + 85.
                while time.monotonic() < until and child.poll() is None:
                    if folder is not None and studio.existing(port):
                        break
                    time.sleep(.3)
                else:
                    raise RuntimeError("station unavailable")
                probe.stdin.write("start\n")
                probe.stdin.flush()
                probe.stdin.close()
                rc = probe.wait(timeout=6 * seconds + 141)
            finally:
                if folder and child.poll() is None:
                    (folder/"stop").touch(exist_ok=False)
                watch.result(timeout=70.)
    require(folder and child.returncode == 0, "station error")
    evidence = json.loads((folder/"summary.json").read_text(encoding="utf8"))
    for k in ["complete", "failure", "surface", "stored_images"]:
        print(k, evidence.get(k), flush=True)
    require(not evidence["failure"] and evidence["complete"] > 0 and evidence["stored_images"] is False,
            "receiver did not verify")
    require(rc == 0, "browser did not verify")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--port", type=int, default=18644)
    p.add_argument("--seconds", type=int, default=12)
    p.add_argument("--chart", action="store_true")
    p.add_argument("--reader", choices=("direct","wide","iocp"), default="direct")
    p.add_argument("--operator", action="store_true")
    p.add_argument("--prefer-reader",action="store_true")
    run(**vars(p.parse_args()))
