"""Run the station's no-reference inspection from raw development pixels.

This checks deployment parity, independently of the scorecard. Do not take
any expected dimensions, files, camera settings or group labels from CLI.
"""
from collections import Counter
import argparse
import time
from development_bench import jp,path,cv2,np,sha,require,get
from review_history import FIT,DIGEST
from geometry_v11 import dashboard
from geometry_v11.studio.inspection import reconstruct


def main(reference=False):
    cv2.setNumThreads(1)
    require(sha(path(FIT))==DIGEST,"sealed input")
    record=get(path(FIT))
    require(record["development_only"] and not record["blind_opened"],"wrong ledger")
    seen=set()
    counts=Counter()
    elapsed=[]
    delta=0.
    delta_px=0.
    start=time.monotonic()
    for key,raw,cam,_ in jp.roster():
        tag=jp.previous.first.data_hash(raw)
        require(len(raw)==8 and key not in seen and tag==record["rows"][key]["sensor_sha256"],
                "wrong exposures")
        seen.add(key)
        actual,audit=reconstruct(raw,cam,fast=not reference)
        require(audit["accelerated"]!=reference,"implementation unavailable")
        require(jp.previous.first.data_hash(raw)==tag and not audit["used_reference"] and
                audit["route"]=="review","input mutation")
        elapsed.append(audit["elapsed_ms"])
        expected=record["rows"][key]["review"]
        if "dims" in expected:
            require(actual and actual["method"]==expected["method"] and
                    audit["visibility"]=="checked","missing output")
            for field in ("xyz","dims","corners","rig_range_mm","left","right"):
                diff=float(np.max(np.abs(np.subtract(actual[field],expected[field]))))
                require(diff<(.0001 if reference else .02),"live and replay diverged in "+field)
                if field in ("left","right"):
                    delta_px=max(delta_px,diff)
                else:
                    delta=max(delta,diff)
            require(abs(actual["volume_cm3"]/expected["volume_cm3"]-1.)<.0004,"volume delta")
            require(audit["boundary"]["applied"]==expected["review"]["applied"] and
                    actual["adjusted"]==audit["boundary"]["applied"],"unsupported refinement")
            counts["applied" if actual["adjusted"] else "unchanged"]+=1
        else:
            require(actual is None and expected["reason"]==audit["combined"],"unexpected result")
            counts["abstained"]+=1
        dashboard.encode(dict(box=actual,evidence=audit))
        if len(seen)%5==0: print("verified",len(seen),flush=True)
    require(seen==set(record["rows"]) and counts==Counter(applied=18,unchanged=1,abstained=8),"incomplete")
    print("max_mm",delta,"max_px",delta_px,"reference",reference)
    print("PASS",len(seen),dict(counts),"elapsed_s",round(time.monotonic()-start,1),
          "processing_ms_p50_p90",np.round(np.percentile(elapsed,[50,90]),1))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--reference",action="store_true")
    main(cli.parse_args().reference)
