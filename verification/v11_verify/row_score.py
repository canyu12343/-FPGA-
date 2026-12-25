"""Seal the complete three-way experiment before the development scorer is used."""
import argparse
from pathlib import Path
from collections import Counter
from dev_pixels import require,sha,store,get,stamp
from geometry_v11.optics import native
from metric_trial import trial_path
import development_bench as dev
import row_replay as driver


PREFIX="right_grid"
METHODS=("stock","protected")


def read(build,label,digest,route):
    root=driver.path(label)
    complete=root/"run.json"
    require(sha(complete)==digest,"session hash")
    signed=get(complete)
    lock=root/"sources.json"
    require(sha(lock)==signed["sources"],"source seal")
    records=get(lock)
    grid,roster=driver.calibration(route)
    engine=driver.gs.folder(records["engine"])
    require(records==driver.locked(build,engine,route,grid) and set(roster)==set(signed["items"]),
            "incomplete or outdated trial")
    rows={}
    for k,code in signed["items"].items():
        path=root/(k+".json")
        require(sha(path)==code,"changed receipt")
        body=get(path)
        driver.item(body,k,body["input"],signed["sources"])
        counts=body["evidence"]
        require(len(counts["cycles"])==8 and counts["loc"]==[0]*8,"fault in location path")
        if route=="stock":require(counts["changes"]==[0]*3 and counts["right_pixels"]==0,"baseline")
        rows[k]=body
    return rows


def summarize(rows):
    totals=Counter()
    for row in rows.values():
        totals.update(row["stability"])
        evidence=row["evidence"]
        for name,k in zip(("disparity","flags","axes_changed"),evidence["changes"],strict=True):
            totals[name]+=k
        totals.update(right_change=evidence["right_pixels"],pixels=evidence["pixels"])
    return dict(totals)


def merge(metric,receipts):
    require(native.connect(),"native geometry")
    config,seal={},{}
    for route,(label,digest) in zip(driver.ROUTES,receipts,strict=True):
        config[route]=read(trial_path(metric),label,digest,route)
        seal[route]=dict(label=label,sha=digest)
    folders=["stock","cross0","cross1"]
    a,b,c=[config[name] for name in folders]
    require(not set(b)&set(c) and set(a)==set(b)|set(c) and len(a)==27,"paired exposures")
    pair={**b,**c}
    rows={}
    for k in a:
        x,y=a[k],pair[k]
        require(x["input"]==y["input"],"different cameras")
        rows[k]=dict(stock=x["result"],protected=y["result"],sensor_sha256=x["input"],
             ms=x["ms"]+y["ms"],evidence=[x["evidence"],y["evidence"]])
    target=dev.path(PREFIX+"_fit_"+stamp()+".json")
    totals={tag:summarize(entries) for tag,entries in [("stock",a),("protected",pair)]}
    sources=driver.dependencies()+[Path(__file__)]
    digest=store(target,dict(rows=rows,methods=METHODS,source=dev.versions(sources),
             development_only=True,accuracy_verified=False,blind_opened=False,
             replay=seal,metrics=totals,physical=False))
    store(dev.path(target.stem+".seal.json"),dict(sha256=digest,methods=METHODS))
    print(target.name,digest,totals,flush=True)
    dev.score(PREFIX,METHODS,target.name,sources)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("metric")
    for name in driver.ROUTES:p.add_argument("--"+name,required=True,nargs=2)
    opt=p.parse_args()
    merge(opt.metric,[getattr(opt,k) for k in driver.ROUTES])
