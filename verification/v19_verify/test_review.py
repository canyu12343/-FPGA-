"""Loopback-only development viewer integration. Never opens a real desktop."""
from time import perf_counter
START = perf_counter()
import json
import subprocess
import threading

from dev_roll import DRIVER, require, save
from review_catalog import Catalog, read_selected
from geometry_v11.studio.server import Server


def run():
    ledger = Catalog()
    ledger.index()
    with Server(None, None, ledger, port=0) as srv:
        t = threading.Thread(target=srv.serve_forever, args=(.05,), daemon=True)
        t.start()
        try:
            before = perf_counter()
            cp = subprocess.run(["node", str(DRIVER/"test_review.cjs"), str(srv.server_port)],
                                check=True, capture_output=True, encoding="utf-8", timeout=160)
        except subprocess.CalledProcessError as err:
            raise RuntimeError(err.stderr[-620:]) from err
        finally:
            srv.shutdown()
            t.join(5)
    report = json.loads(cp.stdout.strip())
    index = ledger.index()
    entries = {str(i): bool(m["v19"]) for i, (m,raw) in enumerate(ledger.payload)}
    require(len(entries) == 27 and index["phase"] == "ready" and report["entries"] == entries
            and report["identity"] == index["v19_digest"] and not t.is_alive(),
            "frontend and predictions differ")
    full = round((before-START)*1.e3 + report["first_ms"], 1)
    print("PASS 27/27",sum(entries.values()),"models; estimates, refusals and 6 controls",
          "process to initial card (ms)", full, "warm P95", report["p95_ms"])
    save("review_test", dict(selected=read_selected()[0], summary=report,
                             first_with_startup_ms=full, images=False, board=False, blind=False))


if __name__ == "__main__":
    run()
