"""Local Edge operator path. Card numbers come from an independent suggestion scan.

This selects known outcomes to exercise UI states. Do not use it for
accuracy, availability or speed estimates. No camera access, no pictures.
"""
from pathlib import Path
import re
import argparse
import threading
import subprocess
import time
from dev_pixels import cv2,require,sha,get,RESULTS
from geometry_v11.studio import server
import guide_history
import test_guide_history as baseline


def choices(name,digest):
    require(re.fullmatch(r"suggested_review_\d{8}_\d{6}_\d{6}\.json",name),"review")
    path=RESULTS/name
    require(sha(path)==digest,"signature")
    meta=get(path)
    require(meta["history"] and meta["development"] and not meta["images_saved"]
        and not meta["automatic"] and meta["versions"]==baseline.versions(),"versions")
    records=meta["records"]
    require(len(records)==27 and [r["index"] for r in records]==list(range(27)),"indices")
    return [next(str(i) for i,r in enumerate(records) if "reason" not in r[k])
            for k in ("corner","face")]


def test(name,digest):
    cv2.setNumThreads(1)
    ids=choices(name,digest)
    ledger=guide_history.Catalog()
    ledger.index()
    ledger.worker.join(300.)
    require(ledger.index()["phase"]=="ready","catalog")
    empty=next(i for i in range(27) if ledger.entry(i)[0]["sample"]["partition"]=="empty")
    print("interaction exercise only",ids,empty,flush=True)
    with server.Server(None,None,ledger,0) as station:
        serving=threading.Thread(target=station.serve_forever,daemon=True)
        serving.start()
        try:
            args=["node",str(Path(__file__).with_name("test_ruler_page.cjs")),str(station.server_port),
                  *ids,str(empty)]
            run=subprocess.run(args,timeout=480,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                  encoding="utf8",errors="replace",creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0))
            print(run.stdout,flush=True)
            require(run.returncode==0 and "PASS " in run.stdout,"interaction")
            until=time.perf_counter()+4.
            while station.ruler.active and time.perf_counter()<until:time.sleep(.05)
            require(station.ruler.active is None,"not released")
        finally:
            station.shutdown()
            serving.join(10.)
    require(choices(name,digest)==ids,"operator drift")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("name")
    parser.add_argument("digest")
    args=parser.parse_args()
    test(args.name,args.digest)
