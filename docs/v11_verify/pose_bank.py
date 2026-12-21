"""Single-view seeds for unlabelled, offline analytic comparisons only."""
from dev_pixels import (np,cv2,observations,cam_ok,stamp_sources,WORK,store,get,require,sha,
                        INPUT_SHA,HD_LOG,HD_INDEX,time,Path,sys,hashlib)
from geometry_v11 import measure
from geometry_v10 import box_native_v10 as native
from collections import Counter
import argparse


def versions():
    return dict(reference=stamp_sources(),primary=sha(Path(measure.__file__)),
         driver=sha(Path(__file__)),native=sha(native.MODULE),
         vga=INPUT_SHA,rtl=HD_INDEX,report=HD_LOG)


def source(tag,group):
    require(group in ("rtl","vga") and tag.isalnum(),"only approved development observations")
    return WORK/("poses_"+tag+"_"+group+".json")


def follow(tag,group):
    p=source(tag,group)
    a=get(p)
    require(a["versions"]==versions() and a["group"]==group and a["train_only"] and not a["physical"],
            "stale seeds")
    for (i,key,cam,data),r in zip(observations(group),a["samples"],strict=True):
        require(i==r["i"] and key==r["source"] and cam==r["camera"],"input changed")
        cam_ok(data,cam)
        yield i,r,data,cam


def run(tag,group):
    path=source(tag,group)
    require(not path.exists() and native.attach(),"check binary and output")
    v=versions()
    start=time.perf_counter()
    rows=[]
    modes=Counter()
    for i,key,cam,data in observations(group):
        cv2.setRNGSeed(472)
        np.random.seed(472)
        cam_ok(data,cam)
        t=time.perf_counter()
        try:base=measure.rigid(data,cam)
        except measure.NUMERIC as ex:base=dict(reason=str(ex)[:80])
        row=dict(source=key,i=i,camera=cam,base=base,ms=1000.*(time.perf_counter()-t))
        rows.append(row)
        modes[base.get("model") or ("other" if base.get("box") else "no_shape")]+=1
        if i%25==0:print(group,i,modes,round(time.perf_counter()-start,2),flush=True)
    require(len(rows)=={"vga":572,"rtl":82}[group] and v==versions(),"source drift")
    print(group,modes)
    print(path.name,store(path,dict(versions=v,group=group,train_only=True,physical=False,samples=rows),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("tag")
    p.add_argument("group",choices=("vga","rtl"))
    cli=p.parse_args()
    run(cli.tag,cli.group)
