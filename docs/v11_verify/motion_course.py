"""Unlabelled, read-only comparison on the sealed Handle1 RTL engineering stream.

The scripted operator presses start twice for each sequence. No geometry
labels enter here. No intermediate image, video, invented exposure or camera.
"""
from range_predict import folder, wire, restore
import handling_predict as archive
from dev_pixels import cv2, np, require, sha, get, Path, store, time, ROOT, stamp
from geometry_v11 import edge_motion, measure
from geometry_v11.joint import current
from geometry_v11.optics import native
from geometry_v11.studio import automatic
import zlib

OUT=ROOT/".sim_out/v11"


def course():
    root=folder("Handle1")
    geom,proof,short=archive.source(root)
    require(not short and proof["generated_in_memory"] and not proof["physically_captured"]
            and proof["experiment"]=="handling_v11" and geom.wire.epoch==95,"profile")
    for i in range(28):
        sub=root/("group_%02d"%i)
        path=sub/"summary.json"
        require(path.resolve(strict=True)==path,"redirected group")
        meta=get(path)
        require(meta["inputs"]==proof and len(meta["frames"])==42,"invalid stream")
        old=None
        raw=[]
        for row in meta["frames"]:
            frame=restore(sub,row,geom)
            require(zlib.crc32(frame["raw"])==frame["crc32"],"crc")
            pos=measure.identity(frame)
            if old is not None:
                archive.motion.follow.link(old,pos)
            old=pos
            raw.append(np.frombuffer(frame["raw"],wire.DTYPE).reshape(480,640))
        yield sha(path),tuple(raw),measure.camera(geom)


def estimate(raw,cam):
    try:
        engine,entry=automatic.guarded(raw,cam,accelerated=True)
        model=entry["unassisted"]
        if engine is None:
            return None,dict(reason=entry["floor"].get("reason") or model.get("reason","missing_views"))
        return engine,model
    except measure.NUMERIC as e:
        return None,dict(reason=str(e)[:64])


def short(b):
    return dict(xyz=list(map(float,b["xyz"])),dims=list(map(float,b["dims"])))


def evaluate(raw,cam):
    seed,model=estimate(raw[8:16],cam)
    second,after=estimate(raw[32:40],cam)
    result=dict(initial=short(model) if seed else model,rest=short(after) if second else after)
    if not seed:return result
    pose=None
    try:
        anchor=edge_motion.Anchor(model,cam,measure.planes(raw[15]))
    except measure.NUMERIC as exc:
        anchor=None
        result["track_reason"]=str(exc)[:70]
    rows=[]
    for j in range(16,len(raw)):
        data=measure.planes(raw[j])
        row=dict(index=j)
        begin=time.perf_counter()
        try:
            b=seed.update(data[:2],*data[2:])
            require(b["fresh"],"stale")
            row["local"]=short(b)
        except measure.NUMERIC as exc:row["local"]=dict(reason=str(exc)[:64])
        row["local_ms"]=1e3*(time.perf_counter()-begin)
        if anchor is not None:
            start=time.perf_counter()
            try:
                a=anchor.locate(data,initial=pose,mode="pose")
                require(a["inherited_dimensions"] and not a["accuracy_verified"],"role")
                pose=a["p"]
                # Drop inherited dimensions from the position-only output.
                row["track"]=dict(xyz=list(map(float,a["box"]["xyz"])))
            except measure.NUMERIC as exc:
                row["track"]=dict(reason=str(exc)[:64])
                anchor=None
            row["track_ms"]=1e3*(time.perf_counter()-start)
        rows.append(row)
    result["pairs"]=rows
    if second is not None:
        result["release"]=[]
        for f in raw[40:]:
            data=measure.planes(f)
            try:checked=short(second.update(data[:2],*data[2:]))
            except measure.NUMERIC as exc:checked=dict(reason=str(exc)[:64])
            result["release"].append(checked)
    return result


def main():
    cv2.setNumThreads(1)
    require(native.connect(),"requires existing accelerator")
    sources={p.name:sha(p) for p in (Path(__file__),*[Path(o.__file__) for o in
                  (automatic,edge_motion,current,measure,native,archive)])}
    rows=[]
    for i,(receipt,frames,cam) in enumerate(course()):
        row=evaluate(frames,cam)
        rows.append(dict(receipt=receipt,cam=cam,**row))
        print(i,row["initial"].get("reason","OK"),row["rest"].get("reason","OK"),
              *(sum("xyz" in p.get(k,{}) for p in row.get("pairs",[])) for k in ("local","track")),
              flush=True)
    path=OUT/("course_"+stamp()+".json")
    require(not path.exists() and path.resolve()==path,"out")
    store(path,dict(rows=rows,synthetic=True,development_only=True,epoch=95,files=sources))
    print(path.name,sha(path))


if __name__=="__main__":
    main()
