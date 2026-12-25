"""Audit numeric stationary-face observations from independent E99 trials.

No captures or real dimensions are opened here. Movement relative to the
within-run median is descriptive only. Missing frames split streaks.
"""
import argparse
from collections import Counter
import numpy as np
from dev_pixels import get,sha,require
from acceptance import directory


def evaluate(trial):
    folder=directory("xyz_stream",trial)
    s=get(folder/"summary.json")
    require(s["rows_sha"]==sha(folder/"observations.json") and s["paired"] and
            not s["stored_images"] and not s["accuracy_verified"],"incorrect observation ledger")
    rows=get(folder/"observations.json")["faces"]
    c=s["counts"]
    orphan=c.get("face_without_ccl",0)
    # The writer archives individual spans only for paired observations.
    # Explicitly charge every unpaired observation and check both totals.
    n=c["patch"]-orphan
    require(0<=orphan<=c["analysed"]-c["ccl"] and 0<n<=c["ccl"] and
            c["patch"]==s["station"]["totals"]["faces"] and
            len(rows)==n,"no surface or incomplete observations")
    a=np.array([v["observed"] for v in rows],float)
    require(a.shape==(n,2) and np.isfinite(a).all() and a.min()>0,"damaged spans")
    m=np.median(a,axis=0)
    require(np.allclose(m,s["summary"]["observed"]["median"]),"paired median")
    print("faces",c["patch"],"unpaired with CCL",orphan,"missing sequence numbers",
          s["station"]["totals"].get("missing",0))
    excursions=(abs(a/m-1.)>.03).any(1)
    intervals=[]
    k0=None
    modes=Counter()
    for r,outlier in zip(rows,excursions,strict=True):
        k=r["frame"]["id"]
        if outlier:
            modes[r["method"]]+=1
            if k0 is None or (k-k0)&0xffffffff!=1:
                intervals.append([k,k,1])
            else:
                intervals[-1][1]=k
                intervals[-1][2]+=1
        k0=k if outlier else None
    print(trial,sha(folder/"summary.json"),flush=True)
    print("rows",len(rows),"of",s["counts"]["analysed"],"median",np.round(m,4),
          "extent",np.round(a.min(0),3),np.round(a.max(0),3))
    print("fractional excursion >3%",sum(excursions),dict(modes),"series",len(intervals),
          "longest",sorted(intervals,key=lambda a:a[-1],reverse=True)[:4])
    print("tracker",s["station"]["modes"],"ambiguous",s["station"]["reasons"].get("nested_outline",0))
    return get(folder/"begin.json")["hardware"]


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("trials",nargs="+")
    opts=parser.parse_args()
    seen=[evaluate(t) for t in opts.trials]
    require(all(s==seen[0] for s in seen),"different firmware")
