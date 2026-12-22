"""Test the optional production diagnostic against sealed geometry, with no access to labels."""
from collections import Counter
import time
from development_bench import cv2,np,require,sha,path,get,jp
from contact_history import FIT,DIGEST,method
from geometry_v11.studio import inspection
from geometry_v11 import dashboard
from geometry_v11.quality import replicate


def main():
    cv2.setNumThreads(1)
    require(sha(path(FIT))==DIGEST,"wrong evidence")
    ledger=get(path(FIT))
    require(ledger["development_only"] and not ledger["blind_opened"],"purpose")
    entries=ledger["rows"]
    counters=Counter()
    delta=[0.,0.]
    latency=[]
    start=time.monotonic()
    for key,raw,cam,_ in jp.roster():
        r=entries.pop(key)
        tag=r["sensor_sha256"]
        require(len(raw)==8 and jp.previous.first.data_hash(raw)==tag,"input")
        model,status=inspection.reconstruct(raw,cam)
        dashboard.encode(dict(primary=model,report=status))
        require(jp.previous.first.data_hash(raw)==tag and not status["used_reference"] and
                status["accelerated"] and status["route"]=="review","input mutation")
        truth=r["support"]
        latency.append(status["elapsed_ms"])
        kind=method(truth)
        counters[kind]+=1
        sub=status.get("contact")
        if kind=="none":
            require(model is None and not sub,"unobserved alternative")
            continue
        require(model and status["visibility"]=="checked" and sub and
                (kind!="review")==sub["applied"] and
                (sub["kind"]==kind if sub["applied"] else "model" not in sub),"selection")
        replicate.Measurement.read(model,cam)
        for actual,expected in [(model,r["review"]),(sub.get("model",model),truth)]:
            require(actual["method"]==expected["method"] and not actual["accuracy_verified"],"route")
            for k in ("dims","xyz","rig_range_mm","corners","left","right"):
                diff=np.max(np.abs(np.subtract(actual[k],expected[k])))
                require(diff<.02,"excess difference in "+k)
                axis=int(k in ("left","right"))
                delta[axis]=max(float(diff),delta[axis])
            require(abs(actual["volume_cm3"]/expected["volume_cm3"]-1.)<.0004,"volume error")
        if sum(counters.values())%4==0:print("checked",sum(counters.values()),flush=True)
    require(not entries and counters==Counter(contact=10,none=8,review=6,two_walls=3),"coverage")
    print("PASS",dict(counters),"max_mm_px",delta,"ms_p50_90",np.percentile(latency,[50,90]),
          "elapsed_s",time.monotonic()-start)


if __name__=="__main__":
    main()
