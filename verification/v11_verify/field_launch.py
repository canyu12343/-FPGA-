"""Compare automatic initialization and 8-frame static solving on identical inputs.

Development only. No field dimensions/known placements used, no camera, no
recording. Shifts are controlled pixel perturbations of archived observations.
They do not simulate a rigid physical move. Resubmitting the eight exposures
is not evidence of an independent subsequent exposure or real-time tracking.
"""
import argparse
from collections import Counter
from pathlib import Path
import json
import time

from dev_pixels import require,cv2,np,stamp,sha,store
from studio_archive import groups,bursts,session,SESSION,EARLY
from field_predict import data_hash
from geometry_v11 import measure,burst
from geometry_v11.optics import native
from geometry_v11.studio import automatic,inspection
import review_history

ROOT=Path(__file__).resolve().parents[2]
RESULTS=ROOT/".sim_out/v11"
SHIFTS=(0,1,2,3,4,8,16,32)


def logs():
    # Do not assume every period had a valid target. Summarise only the
    # validated interval of a local session that tried to acquire a solid.
    counters=Counter()
    totals=Counter()
    files={}
    folder=ROOT/"board_test_kit/results_v11"
    for p in sorted(folder.glob("contest_20261223_*/summary.json")):
        require(p.resolve(strict=True)==p,"redirected receipt")
        r=json.loads(p.read_bytes())
        sec=(r.get("solids") or {}).get("counts") or {}
        if not (r["valid_interval"] and sec.get("attempts",0)>0 and not r.get("failure")):continue
        require(not r["stored_images"] and r["complete"]==r["totals"]["received"]
                and sec.get("published",0)==r["totals"].get("solids",0),"inconsistent summary")
        counters.update(sec)
        totals.update(r["totals"])
        files[p.parent.name]=sha(p)
    return dict(eligible=len(files),sources=files,discovery=dict(counters),frames=dict(totals))


def scenes():
    # Restrict reads to the observed development roll and empty-floor controls.
    _,saved=review_history.records()
    home=session(SESSION)
    seen=set()
    for batch in (groups(EARLY),bursts(home,"empty_ref"),bursts(home,"dev_tune")):
        for key,frames,cam in batch:
            tag=key[:7]
            require(tag not in seen and tag in saved,"unexpected roll entry")
            seen.add(tag)
            p,score=saved[tag]
            require(len(frames)==8 and p["sensor_sha256"]==data_hash(frames),"capture mismatch")
            yield tag,frames,cam,p,score
    require(seen==set(saved) and len(seen)==27,"missing entry")


def slide(a,x):
    if x==0:return a
    b=np.zeros_like(a)
    if x>0:b[:,x:]=a[:,:-x]
    else:b[:,:x]=a[:,-x:]
    return b


def challenge(engine,planes,dx):
    try:
        left,right,q,c=[slide(k,dx) for k in planes]
        t=engine.update((left,right),q,c)
        require(t["fresh"] and t["evidence"]["shift_px"]<2.8,"stale output")
        return dict(reason="ok",shift=round(float(t["evidence"]["shift_px"]),4),
                    dims=np.round(t["dims"],5).tolist())
    except measure.NUMERIC as exc:
        return dict(reason=str(exc)[:70])


def compare(raw,cam,fast):
    t=time.perf_counter()
    static,status=inspection.reconstruct(raw,cam,fast=fast)
    manual_ms=(time.perf_counter()-t)*1e3
    begin=time.perf_counter()
    try:
        engine,record=automatic.guarded(raw,cam,accelerated=fast)
        note=next((entry.get("reason") for entry in (record["floor"],record["unassisted"])
                   if entry.get("reason")), "missing_views") if engine is None else "ok"
    except measure.NUMERIC as exc:
        engine=None
        note=str(exc)[:70]
    elapsed=(time.perf_counter()-begin)*1000.
    row=dict(static=static is not None,manual_reason=status.get("combined","unknown"),
             automatic=engine is not None,acquisition=note,auto_ms=elapsed,manual_ms=manual_ms,
             refits=[],shifted=[])
    if static:row.update(static_dims=np.asarray(static["dims"]).tolist())
    if engine is None:return row
    row["auto_dims"]=np.asarray(record["unassisted"]["dims"]).tolist()
    row["refits"]=[challenge(engine,measure.planes(f),0) for f in raw]
    for n in SHIFTS:
        for s in ((-1,1) if n else (1,)):
            row["shifted"].append(dict(dx=n*s,**challenge(engine,measure.planes(raw[-1]),n*s)))
    return row

def summary(rows):
    valid=[r for r in rows if not r["empty"]]
    empty=[r for r in rows if r["empty"]]
    require(len(valid)==21 and len(empty)==6,"wrong denominators")
    shifts={}
    for d in SHIFTS:
        tests=[i for r in valid for i in r["shifted"] if abs(i["dx"])==d]
        shifts[str(d)]=dict(total=len(tests),accepted=sum(i["reason"]=="ok" for i in tests),
                         reasons=dict(Counter(i["reason"] for i in tests)))
    report=dict(static=sum(r["static"] for r in valid),auto=sum(r["automatic"] for r in valid),
                agreed=sum(r["static"]==r["automatic"] for r in valid),
                static_empty=sum(r["static"] for r in empty),auto_empty=sum(r["automatic"] for r in empty),
                refits=sum(x["reason"]=="ok" for r in valid for x in r["refits"]),
                reasons=dict(Counter(r["acquisition"] for r in valid)),shift_trials=shifts,
                elapsed={k:np.percentile([t[k] for t in rows],[50,90]).tolist() for k in ("manual_ms","auto_ms")})
    return report


def main():
    cv2.setNumThreads(1)
    fast=native.connect()
    sources={Path(m.__file__).name:sha(Path(m.__file__)) for m in (automatic,inspection,native,burst)}
    sources["driver"]=sha(Path(__file__))
    before=logs()
    print("Archived sessions",before["eligible"],before["discovery"],flush=True)
    rows=[]
    for i,(tag,raw,cam,record,score) in enumerate(scenes()):
        row=compare(raw,cam,fast)
        require(data_hash(raw)==record["sensor_sha256"],"mutation")
        row.update(ref=tag,empty=score is None,
                   signal=round(float(burst.check([(x["raw_left"],x["raw_right"]) for x in raw])),4))
        rows.append(row)
        print(i+1, row["static"],row["automatic"],row["acquisition"],
              sum(r["reason"]=="ok" for r in row["refits"]),round(row["auto_ms"]),flush=True)
    result=summary(rows)
    dest=RESULTS/("field_launch_"+stamp()+".json")
    require(dest.resolve()==dest and not dest.exists(),"destination")
    store(dest,dict(development=True,blind=False,live_test=False,independent_followups=False,
                    sources=sources,accelerated=fast,history=before,rows=rows,stats=result))
    print("Launch",result["static"],result["auto"],result["refits"],result["reasons"])
    print("Controls",result["static_empty"],result["auto_empty"])
    print("Artificial pixel shift",[(n,v["accepted"],v["total"]) for n,v in result["shift_trials"].items()])
    print("REPORT",dest.name,sha(dest))
    require(not result["static_empty"] and not result["auto_empty"],"false positive")


if __name__=="__main__":
    main()
