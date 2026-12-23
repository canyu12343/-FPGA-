"""Read-only, loopback-only verification. No screenshots or browser profiles."""
import argparse,subprocess,threading
from pathlib import Path
from dev_pixels import cv2,require
from geometry_v11.studio import server
import ground_history as history


def audit(legacy=False):
    cv2.setNumThreads(1)
    ledger=history.Catalog()
    ledger.index()
    ledger.worker.join(300.)
    require(ledger.index()["phase"]=="ready","unavailable sealed review")
    with server.Server(None,None,ledger,0) as station:
        serving=threading.Thread(target=station.serve_forever,daemon=True)
        serving.start()
        try:
            scripts=["test_ground_page.cjs"]
            if legacy:scripts.append("studio_support.cjs")
            for name in scripts:
                run=subprocess.run(["node",str(Path(__file__).with_name(name)),str(station.server_port)],
                    timeout=420,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,encoding="utf8",
                    errors="replace",creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0))
                print(name,run.stdout,flush=True)
                require(run.returncode==0 and "PASS " in run.stdout,"browser assertions")
        finally:
            station.shutdown()
            serving.join(10.)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--legacy",action="store_true")
    audit(p.parse_args().legacy)
