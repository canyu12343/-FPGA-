"""No scene files or labels enter the call to trial(). Development data only."""
from dev_pixels import (sha,Path,get,WORK,store,require,time,np,cv2,stamp_sources,cam_ok,observations)
from geometry_v11 import support_views as model,table_native
from geometry_v10 import box_native_v10 as native
from shell_predict import camera_data,SOURCES
import argparse


def version():
    home=Path(model.__file__).parent
    parts=(Path(__file__),Path(__file__).with_name("shell_predict.py"),native.MODULE,table_native.MODULE,
           *[home/k for k in ("measure.py","table_native.py","optical_table.cpp","support_views.py","panels.py")])
    return dict(base=stamp_sources(),local={p.name:sha(p) for p in parts})


def path(key,label,part,total):
    require(label.isalnum() and key in SOURCES and 0<=part<total<=8,"new run tag")
    return WORK/("support_%s_%s_%d_%d.json"%(key,label,part,total))


def run(key,label,part,total):
    dst=path(key,label,part,total)
    require(not dst.exists() and table_native.attach() and native.attach(),"use a new name, check DLLs")
    versions=version()
    generator=camera_data(key) if key in SOURCES[2:] else observations(key)
    start=time.perf_counter()
    rows=[]
    for j,h,cam,a in generator:
        # Pre-specified endpoints, including empty tables. The other sets
        # are evaluated in full, including all their controls.
        if key=="Burst1" and j%10!=8:continue
        if (j//10 if key=="Burst1" else j)%total!=part:continue
        cam_ok(a,cam)
        methods={}
        for k in range(3):
            name=model.METHODS[(j+k)%3]
            cv2.setRNGSeed(472)
            np.random.seed(472)
            t=time.perf_counter()
            v=model.trial(a,cam,name)
            methods[name]=dict(v,ms=1.e3*(time.perf_counter()-t))
        rows.append(dict(i=j,hash=h,cam=cam,views=methods))
        if len(rows)%5==0:print(key,len(rows),round(time.perf_counter()-start,2),flush=True)
    n=dict(vga=572,rtl=82,Range1=80,Burst1=48)[key]
    require(len(rows)==len(range(part,n,total)) and version()==versions,"source or run length changed")
    print("SEALED",key,part,total,store(dst,dict(rows=rows,version=versions,physical=False,development=True)))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("key",choices=SOURCES)
    p.add_argument("label")
    p.add_argument("part",type=int)
    p.add_argument("total",type=int)
    run(**vars(p.parse_args()))
