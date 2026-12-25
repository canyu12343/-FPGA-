"""Four models, identical cold input. No reference dimensions, indices or camera frames in predictions."""
from dev_pixels import (sha,store,get,WORK,ROOT,cam_ok,observations,stamp_sources,Path,
    time,np,require,INPUT_SHA,HD_INDEX,HD_LOG)
from geometry_v11 import binocular_shell as shell,measure as m,table_native
import argparse

TAG=("plane","plane_edges","aligned","aligned_edges")
SOURCES=("vga","rtl","Range1","Burst1")


def version():
    paths=["binocular_shell.py","in_frame_fit.py","direct_box.py","silhouette.py","measure.py",
           "panels.py","table_native.py","optical_table.cpp"]
    return dict(base=stamp_sources(),extra={p.name:sha(p) for p in (Path(__file__),
        table_native.MODULE,*[Path(m.__file__).parent/f for f in paths],
        *[Path(__file__).with_name(f) for f in ("range_predict.py","range_stream.py","burst_stream.py")])})


def trial(data,cam):
    begin=time.perf_counter()
    info={}
    est={}
    try:
        seeds=shell.seed(data,cam)
        table,_,_,p,info=seeds
    except m.NUMERIC as e:
        dt=1.e3*(time.perf_counter()-begin)
        return dict(views={k:dict(reason=str(e)[:78],ms=dt) for k in TAG})
    seconds=time.perf_counter()-begin
    for mode in (0,1):
        if mode:
            t=time.perf_counter()
            try:
                table,p,stats=shell.registered(data,seeds)
                dy=stats["shift_y_px"]
                info["alignment"]=stats
            except m.NUMERIC as e:
                dt=(seconds+time.perf_counter()-t)*1.e3
                for k in TAG[2:]:est[k]=dict(reason=str(e)[:78],ms=dt)
                break
            seconds+=time.perf_counter()-t
        else:dy=0.
        for edges in (False,True):
            t=time.perf_counter()
            try:
                v=shell.estimate(data,cam,p,table,edges,dy)
                require(v["depth_proof"]["cells"]>=4,"insufficient verification")
            except m.NUMERIC as e:v=dict(reason=str(e)[:78])
            est[TAG[mode*2+edges]]=dict(v,ms=(seconds+time.perf_counter()-t)*1.e3)
    return dict(info=info,views=est)


def camera_data(key):
    from range_predict import identity,folder,restore
    from burst_stream import context
    root=folder(key)
    first=get(root/"group_00/summary.json")
    _,_,geom,_,_,origin=(identity if key.startswith("Range") else context)(first["inputs"]["key"])
    require(origin["generated_in_memory"] and not origin["physically_captured"],"synthetic only")
    for j in range(8 if key.startswith("Range") else 48):
        folder=root/("group_%02d"%j)
        s=get(folder/"summary.json")
        require(s["inputs"]==origin and len(s["frames"])==10,"incorrect simulation")
        for k,r in enumerate(s["frames"]):
            f=restore(folder,r,geom)
            require(f["certificate"]["loc_ok"] and not f["certificate"]["loc_error"],"bad event")
            yield 10*j+k,r["hash"],m.camera(geom),m.planes(f)


def file(key,tag):
    require(key in SOURCES and tag.isalnum(),"source")
    return WORK/("binocular_"+key+"_"+tag+".json")


def run(tag,key):
    dest=file(key,tag)
    require(not dest.exists() and table_native.attach(),"tag in use or no verifier")
    past=version()
    records=[]
    gen=observations(key) if key in SOURCES[:2] else camera_data(key)
    for i,h,cam,data in gen:
        cam_ok(data,cam)
        result=trial(data,cam)
        records.append(dict(i=i,key=h,cam=cam,**result))
        if not len(records)%50:print("DONE",len(records))
    require(past==version() and len(records)==dict(vga=572,rtl=82,Range1=80,Burst1=480)[key],"modified")
    print("SEALED",key,store(dest,dict(records=records,version=past,physical=False,train_only=True,
                sources=[INPUT_SHA,HD_INDEX,HD_LOG])))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("tag")
    p.add_argument("key",choices=SOURCES)
    run(**vars(p.parse_args()))
