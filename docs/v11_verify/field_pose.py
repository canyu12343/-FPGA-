"""Test rigid pose against the same development-only wrong-frame controls.

A holder of a geometric prior gets a position at most. No raw pixels leave
memory. The non-wrapping image shifts are stress perturbations, not a moving
camera or independent exposures. The detector is never given box dimensions.
"""
from collections import Counter
from pathlib import Path
import time
import field_launch
from dev_pixels import cv2, np, require, sha, store, stamp
from geometry_v11 import edge_motion, measure
from geometry_v11.joint import pose_witness
from geometry_v11.optics import native
from motion_course import estimate, OUT


def start():
    candidates=[]
    cache={}
    bad=Counter()
    for tag,raw,cam,_,score in field_launch.scenes():
        data=tuple(np.ascontiguousarray(t) for t in measure.planes(raw[-1]))
        blank=score is None
        cache[tag]=data,blank
        engine,box=estimate(raw,cam)
        if not engine:
            if not blank:bad[box["reason"]]+=1
            continue
        require(not blank,"model in empty control")
        try:
            a=edge_motion.Anchor(box,cam,data)
            e=pose_witness.Evidence(engine,a)
        except measure.NUMERIC as ex:
            bad[str(ex)[:70]]+=1
            continue
        candidates.append((tag,a,e))
    require(len(cache)==27 and len(candidates)+sum(bad.values())==21,"missing inputs")
    return cache,candidates,bad


def attacks(here,cache):
    (l,r,q,c),_=cache[here]
    yield "right_missing",(l,np.zeros_like(r),q,c)
    yield "left_missing",(np.zeros_like(l),r,q,c)
    yield "invalid_range",(l,r,np.full_like(q,65535),c)
    yield "no_confidence",(l,r,q,np.zeros_like(c))
    # Legacy perturbation, including wrapping 65535 to 95 at invalid pixels.
    yield "offset_range",(l,r,(q+96).astype("u2"),c)
    for there,((a,b,d,v),blank) in cache.items():
        if here==there:continue
        yield ("empty" if blank else "change"),(a,b,d,v)
        yield "other_right",(l,b,q,c)
        yield "other_range",(l,r,d,v)


def run():
    cv2.setNumThreads(1)
    require(native.connect(),"existing accelerator not available")
    sources={p.name:sha(p) for p in (Path(__file__),Path(pose_witness.__file__),Path(edge_motion.__file__),
                                    Path(field_launch.__file__))}
    cache,anchors,failed=start()
    print("Dev",len(anchors),failed,flush=True)
    totals=Counter()
    fitted=Counter()
    checked=Counter()
    timings=[]
    def one(name,data):
        totals[name]+=1
        begin=time.perf_counter()
        try:
            fit=anchor.locate(data,mode="pose")
            fitted[name]+=1
            evidence.check(fit,*data[2:])
            checked[name]+=1
        except measure.NUMERIC:
            return
        finally:
            if name.startswith("dx"):timings.append((time.perf_counter()-begin)*1e3)
    for tag,anchor,evidence in anchors:
        here=cache[tag][0]
        for dx in (0,1,-1,2,-2,3,-3,4,-4,6,-6,8,-8):
            one("dx"+str(abs(dx)),tuple(field_launch.slide(p,dx) for p in here))
        for kind,attack in attacks(tag,cache):
            one(kind,attack)
    rows={name:dict(n=n,tracked=fitted[name],supported=checked[name]) for name,n in totals.items()}
    negatives=[name for name in totals if not name.startswith("dx")]
    require(sum(totals[k] for k in negatives)==83*len(anchors),"missing challenge")
    print("Inputs | Edge only | Two faces")
    for n,r in rows.items():print(n,*r.values())
    path=OUT/("pose_dev_"+stamp()+".json")
    require(path.resolve()==path and not path.exists(),"report")
    store(path,dict(development_only=True,synthetic_motion=True,verified_movement=False,anchors=len(anchors),
                    startup_failures=dict(failed),rows=rows,sources=sources,
                    delta_ms=np.percentile(timings,[50,90,100]).tolist() if timings else []))
    print(path.name,sha(path))


if __name__=="__main__":
    run()
