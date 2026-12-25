"""Numerical replay of the live display gate for a motionless target.

A median box is a repeatability reference only. No correctness labels.
"""
from live_binding import RESULTS,get,np,store,sha,Path,require,re,stamp,stats
from geometry_v11 import live_roi
import argparse

def analyze(test):
    require(re.fullmatch(r"optics_\d{8}_\d{6}_\d{6}",test),"session")
    root=RESULTS/test
    path=root/"numeric.json"
    summary=get(root/"summary.json")
    timing=get(root/"timing.json")
    require(summary["hardware_matches"] and summary["timing"]==sha(root/"timing.json") and
            timing["evidence"]==sha(path),"unverified acquisition")
    rows=get(path)["rows"]
    require(len(rows)==summary["validated"],"missing terminal records")
    proposals=[live_roi.proposal(v) for v in rows]
    usable=[v for v in proposals if v is not None]
    present=[live_roi.stable(rows[max(0,i-2):i+1]) for i in range(len(rows))]
    result=dict(n=len(rows),raw=len(usable),shown=sum(present),reference="repeatability_only",
                source=sha(path),implementation=sha(Path(live_roi.__file__)),test=sha(Path(__file__)))
    if usable:
        median=np.median(usable,axis=0)
        def iou(a):
            x,y,u,v=a[:4]
            X,Y,U,V=median[:4]
            inter=max(0,min(u,U)-max(x,X))*max(0,min(v,V)-max(y,Y))
            return float(inter/((u-x)*(v-y)+(U-X)*(V-Y)-inter))
        shown=[v for v,flag in zip(proposals,present,strict=True) if flag]
        result.update(raw_low=sum(iou(a)<.5 for a in usable),shown_low=sum(iou(a)<.5 for a in shown),
                 box=median.tolist(),range_raw=stats([v[4] for v in usable]),
                 range_shown=stats([v[4] for v in shown]))
    dest=RESULTS/("screen_"+stamp()+".json")
    print(dest.name,store(dest,result,True))
    print({k:v for k,v in result.items() if k not in ("source","test","implementation")})

if __name__=="__main__":
    a=argparse.ArgumentParser()
    a.add_argument("session")
    analyze(a.parse_args().session)
