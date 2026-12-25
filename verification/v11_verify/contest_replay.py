"""Offline head-to-head. Test coverage includes empty scenes and hard rejects."""
from dev_pixels import (np,cv2,observations,cam_ok,stamp_sources,WORK,store,dump,require,sha,stamp,
                        INPUT_SHA,HD_LOG,HD_INDEX,time,Path,sys,hashlib)
import metrology_v6 as v6
import metrology_v7 as v7
import argparse

def candidates(l,r,q,c,cam,name):
    if name=="joint_H":
        m=v6.measure_box_v6(l,r,q,**cam,mode="joint_H",conf_u8=c)
    elif name=="v7":
        m=v7.measure_box_v7(l,r,q,**cam,conf_u8=c)
    else:raise ValueError("unknown method")
    if not m.get("valid"):return dict(reason=m.get("reject_reason","reject"))
    a=np.array([m[k] for k in ("L_mm","W_mm","H_mm")])
    if not np.isfinite(a).all() or min(a)<=0:return dict(reason="nonphysical_result")
    result=dict(dims=a.tolist(),reason="estimate",publishable=bool(m.get("publishable",False)))
    return result

def run(mode,part,count,tag):
    require(0<=part<count<=8 and tag.isalnum(),"worker")
    versions=stamp_sources()
    start=time.monotonic()
    folder=WORK/tag
    folder.mkdir(parents=True,exist_ok=True)
    dst=folder/f"{mode}_{part}_{count}.json"
    require(not dst.exists(),"new experiment tag required")
    rows=[]
    for group in ("rtl","vga"):
        for i,key,cal,a in observations(group):
            if i%count!=part:continue
            cam_ok(a,cal)
            t=time.perf_counter()
            cv2.setRNGSeed(472)
            np.random.seed(472)
            row=candidates(*a,dict(cal),mode)
            rows.append(dict(group=group,i=i,source=key,camera=cal,ms=(time.perf_counter()-t)*1000,**row))
            if len(rows)%20==0:print(group,i,len(rows),round(time.monotonic()-start,2),flush=True)
    require(stamp_sources()==versions and len(rows)==sum(len(range(part,n,count)) for n in (82,572)),"partial")
    result=dict(train_only=True,physical=False,tag=tag,method=mode,part=part,count=count,
                vga=INPUT_SHA,rtl=HD_INDEX,report=HD_LOG,versions=versions,rows=rows)
    print("FINISH",dst.name,store(dst,result),len(rows),round(time.monotonic()-start,2),flush=True)
if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("mode",choices=("joint_H","v7"))
    p.add_argument("tag")
    p.add_argument("part",type=int)
    p.add_argument("count",type=int)
    o=p.parse_args()
    run(o.mode,o.part,o.count,o.tag)
