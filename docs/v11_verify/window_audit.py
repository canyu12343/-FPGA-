"""Separate host loss, texture, lighting and localized changes on E99.

Only bounded, disjoint stationary windows are considered. No browser,
device change, image output, illumination correction or threshold change.
"""
import argparse
from collections import Counter
import time
from pathlib import Path
from dev_pixels import np,cv2,sha,stamp,store,RESULTS,require
from udp_contest_v9 import DTYPE
from geometry_v11 import measure,stationary,burst
from geometry_v11.quality import cloud_input,row_error
from geometry_v11.studio.stream import Rates
from reader_budget import preferred
from live_binding import current


def comparison(a,b):
    diff=cv2.subtract(a,b,dtype=cv2.CV_16S)
    z=cv2.boxFilter(diff,cv2.CV_32F,(6,6),normalize=True)[3:-2:2,3:-2:2]
    sample=z[::3,::3]
    center=float(np.median(sample))
    sigma=1.4826*float(np.median(abs(sample-center)))
    scale=9.*max(1.,sigma)
    strength=abs(z-center)
    y,x=np.unravel_index(np.argmax(strength),z.shape)
    score=max(abs(center)/4.,float(strength[y,x])/scale)
    region=3*(y*3//z.shape[0])+x*3//z.shape[1]
    count=int((strength>scale).sum())
    return score,float(strength[y,x]),float(center),sigma,int(region),count


def audit(ring,geom):
    stationary.order(ring)
    for f in ring:
        geom.identity(f)
        cert=f["certificate"]
        require(abs(cert["skew_lines"])<=1 and cert["loc_ok"] and not cert["loc_error"],"clock_or_locator")
    raw=[np.frombuffer(f["raw"],DTYPE).reshape(480,640) for f in ring]
    images=[(f["raw_left"].copy(),f["raw_right"].copy()) for f in raw]
    values=[]
    hot=Counter()
    for a in images[:-1]:
        for eye,(u,v) in enumerate(zip(a,images[-1],strict=True)):
            metrics=comparison(u,v)
            if metrics[0]>1.:hot[str(eye)+"."+str(metrics[4])]+=1
            values.append(metrics)
    score,level,offset,spread,_,count=max(values)
    require(abs(burst.check(images)-score)<1.e-5,"motion reference")
    signal=measure.describe(ring[-1])
    f=raw[-1]
    local=row_error.estimate(f["left"],f["right"],f["disp_q"],f["conf"])
    cells=row_error.cells(local)
    return dict(motion=score,peak=level,mean_shift=offset,sigma=spread,exceed=count,
        changed=sum(v[0]>1. for v in values),hot=dict(hot),
        luma=signal["luma"],dark=signal["dark"] or signal["dim"],glare=signal["glare"],
        usable=signal["trusted"],invalid=signal["invalid"],row_count=len(cells),
        row_px=(float(np.median(abs(cells[:,4]))) if len(cells) else None))


def run(seconds,boost):
    import psutil
    cv2.setNumThreads(1)
    require(6<=seconds<=90,"time")
    _,geom,grid=current()
    require(geom.wire.epoch==99,"hardware revision")
    rates=Rates()
    attempts,windows,hz=Counter(),[],[]
    device=cloud_input.live(geom,grid,reader="direct")
    seen=set()
    psutil.cpu_percent(interval=None)
    with (preferred(device) if boost else device) as source:
        began=time.monotonic()
        while time.monotonic()-began<seconds and not source.closed:
            rates.ingest(source.drain()[0])
            ring=source.read(time.perf_counter())[1]
            if len(ring)!=8 or any(f["frame_id"] in seen for f in ring):
                time.sleep(.006)
                continue
            seen.update(f["frame_id"] for f in ring)
            try:row=audit(ring,geom)
            except ValueError as ex:
                attempts[str(ex)[:60]]+=1
                continue
            windows.append(row)
            hz.append(float(psutil.cpu_percent(interval=None)))
    rates.ingest(source.drain()[0])
    require(not source.failure and len(seen)%8==0,"receiver error")
    region=Counter()
    for row in windows:region.update(row["hot"])
    q={}
    for k in ("motion","peak","sigma","mean_shift","changed","exceed","luma","usable",
                "invalid","row_count","row_px"):
        v=[r[k] for r in windows if r[k] is not None]
        if len(v):q[k]=np.round(np.percentile(v,[10,50,90],axis=0),4).tolist()
    stats=rates.report()
    results=dict(frames=stats.get("totals",{}).get("received",0),expected=stats.get("expected"),
        rx=stats.get("rx_hz"),sensor=stats.get("hardware_hz"),checked=len(windows),faults=dict(attempts),
        steady=sum(r["motion"]<=1. for r in windows),dim=sum(r["dark"] for r in windows),
        glare=sum(r["glare"] for r in windows),deciles=q,
        changed_zones=dict(region),load_median_pct=None if not hz else float(np.median(hz)))
    print(results,flush=True)
    out=RESULTS/("stationary_check_"+stamp()+".json")
    print(out.name,store(out,dict(hardware=True,numeric_only=True,stored_images=False,
          prefer_reader=boost,seconds=seconds,source=sha(Path(__file__)),results=results,
          rx=stats,windows=windows)))
    require(bool(windows),"no consecutive octet")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--seconds",type=int,default=24)
    p.add_argument("--prefer-reader",action="store_true")
    cfg=p.parse_args()
    run(cfg.seconds,cfg.prefer_reader)
