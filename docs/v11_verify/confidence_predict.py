"""Independent desk acquisitions on the generated handling/short development streams."""
from warm_predict import (get,sha,store,require,Path,cv2,np,argparse,time,source,folder,
    m,fs,table_native,native,rad,load,pins as base)
from geometry_v11 import desk_confidence as dc,bench_monitor as monitor,bench_continuity as gate


def pins():
    paths=(Path(__file__),Path(dc.__file__),Path(gate.__file__),Path(dc.bench_witness.__file__))
    return dict(parent=base(),files={p.name:sha(p) for p in paths})


def check(v,f,data,desk):
    require(v["frame"]==m.identity(f) and v["empty"]==desk.origin and
        v["accuracy_verified"] is v["inherited_dimensions"] is False,"source")
    if not v.get("box"):return
    d=v["depth_proof"]
    require(dc.validated(d,v["solid"]) and monitor.confirmed(v["solid"]),"depth evidence")
    if d.get("basis")=="textured":
        try:fs.depth_proof(v["box"],data,desk.cam)
        except ValueError as exc:require(str(exc)=="depth_conflict","not a texture failure")
        else:raise ValueError("unnecessary alternative")
        trials=[(dc.subset(data,0x40),d),(dc.subset(data,0xc0),d["refined"])]
        walls=dc.solid_wall.side(v["box"],data,desk.table,desk.noise)
        require(dc.solid_wall.accept(walls) and dc.solid_wall.spread(walls),"missing wall")
    else:trials=[(data,d)]
    for raster,expected in trials:
        py=fs.depth_proof(v["box"],raster,desk.cam)
        require(all(py[k]==expected[k] for k in ("cells","agree","trusted")) and
            abs(py["median_px"]-expected["median_px"])<1.e-6,"witness mismatch")


def cold(f,desk,geom):
    t=time.perf_counter()
    key=m.identity(f)
    data=desk.read(geom,f)
    try:
        value=dc.measured(desk,data,key)
    except m.NUMERIC as exc:
        value=dict(frame=key,empty=desk.origin,reason=str(exc)[:72],route="rejected",
              inherited_dimensions=False,accuracy_verified=False)
    value.update(ms=(time.perf_counter()-t)*1.e3)
    check(value,f,data,desk)
    return value


def run(name,label,groups):
    require(name in ("Handle1","Move1") and label.isalnum() and table_native.attach() and
           native.attach() and rad.attach(),"setup")
    cv2.setNumThreads(1)
    root=folder(name)
    geom,proof,short=source(root)
    code=pins()
    first=1 if short else 15
    for k in groups:
        require(0<=k<(8 if short else 28),"group")
        g=root/("group_%02d"%k)
        path=g/("confidence_"+label+".json")
        args=dict(pins=code,first=first,physical=False,development=True,input=sha(g/"summary.json"),
            parent=sha(g/"handling_A.json"))
        if path.exists():
            a=get(path)
            require(all(a[key]==v for key,v in args.items()),"stale prediction")
            continue
        frames,desk=load(root,geom,proof,short,k)
        rows=[cold(f,desk,geom) for f in frames[first:]]
        require(code==pins(),"changed sources")
        tag=store(path,dict(args,rows=rows,empty=desk.origin),True)
        print(name,k,len(rows),sum(bool(v.get("box")) for v in rows),
              sum(v.get("depth_proof",{}).get("basis")=="textured" for v in rows),tag,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("label")
    p.add_argument("--groups",nargs="+",required=True,type=int)
    run(**vars(p.parse_args()))
