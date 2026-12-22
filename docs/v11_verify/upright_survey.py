"""Numerical audit of new independently initialised single-frame fits. Live only."""
from facet_survey import (m,current,stamp,RESULTS,sha,Path,require,snap,HTTPConnection,time,
    numeric,np,cv2,store,argparse,Counter,sources)
from geometry_v11 import upright

NAMES=tuple(a+"_"+b for a in upright.SOURCES for b in upright.FITS)


def versions():
    return dict(base=sources(),front={p.name:sha(p) for p in
        (Path(__file__),Path(upright.__file__),Path(upright.front_fit.__file__))})


def solve_all(data,cam):
    t=time.perf_counter()
    try:stage=upright.edge.table_fit(data,cam)
    except m.NUMERIC as exc:
        stage=None
        reason=str(exc)[:70]
    prep=time.perf_counter()-t
    out={}
    for name in NAMES:
        t=time.perf_counter()
        try:
            if stage is None:raise ValueError(reason)
            value=upright.run(data,cam,*name.split("_"),desk=stage)
        except m.NUMERIC as exc:value=dict(reason=str(exc)[:76])
        value.update(ms=1000*(prep+time.perf_counter()-t))
        out[name]=value
    return out


def observe(count):
    require(0<count<=240,"field budget")
    cv2.setNumThreads(1)
    _,geom,_=current()
    cam=m.camera(geom)
    rev=versions()
    dest=RESULTS/("upright_"+stamp())
    dest.mkdir()
    print(dest.name,flush=True)
    rows=[]
    key=""
    c=HTTPConnection("127.0.0.1",18613,timeout=2)
    try:
        for k in range(count):
            try:meta,d=snap(c,geom,key)
            except TimeoutError:
                rows.append(dict(reason="missing"))
                continue
            key=meta["key"]
            row={j:meta[j] for j in ("frame","trusted","invalid","dim","dt","loc_ok","loc_error","hw")}
            if row["dim"] or not row["loc_ok"] or row["loc_error"]:row["reason"]="invalid_input"
            else:row["values"]={name:numeric(v) for name,v in solve_all(d,cam).items()}
            rows.append(row)
            print(k,meta["frame"]["id"],[np.round(v["dims"],2).tolist() if v.get("dims") else
                       v.get("reason") for v in row.get("values",{}).values()],flush=True)
            del d
    finally:c.close()
    require(rev==versions(),"changed algorithm")
    report={}
    for name in NAMES:
        items=[r.get("values",{}).get(name,r) for r in rows]
        a=[v for v in items if v.get("dims")]
        v=dict(outputs=len(a),failures=dict(Counter(k.get("reason") for k in items if not k.get("dims"))))
        if a:
            for field in ("dims","volume_cm3","rig_range_mm","ms","xyz"):
                v[field]=np.percentile([k[field] for k in a],[5,50,95],axis=0).round(5).tolist()
        report[name]=v
        print(name,v["outputs"],v.get("dims"),v.get("ms"),v["failures"],flush=True)
    print("SEALED",store(dest/"summary.json",dict(sources=rev,rows=rows,summary=report,
          physical=True,accuracy_verified=False,continuous=False,requested=count),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--count",default=32,type=int)
    observe(**vars(p.parse_args()))
