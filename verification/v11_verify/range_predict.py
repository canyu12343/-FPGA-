"""Make predictions without object labels. Associate two exposures only in the paired route."""
from range_stream import folder,identity,N,wire
from dev_pixels import sha,require,get,store,Path,np,time,cv2,sys,stamp_sources,ROOT
from geometry_v11 import measure as m,reference
import argparse

SINGLE=("fast","anchored","hardware_gate","joint_H","v7","rigid","live_model")

def deps():
    return {**stamp_sources(),**{str(p.relative_to(ROOT)):sha(p) for p in
            (Path(__file__),*[Path(m.__file__).parent/f for f in
                 ("measure.py","scene.py","visible.py","anchored.py","panels.py","reference.py")])}}

def restore(group,r,geom):
    path=group/r["pixels"]
    require(path.parent==group and path.resolve()==path and path.name.startswith("synthetic_") and
            sha(path)==r["hash"],"untrusted stream")
    raw=path.read_bytes()
    a=np.frombuffer(raw,wire.DTYPE).reshape(480,640)
    frame=dict({k:a[k] for k in wire.DTYPE.names},width=640,height=480,cfg_epoch=geom.wire.epoch,
        calib_id=geom.wire.calib_id,frame_id=r["seq"],flags=geom.wire.flags|1,frac=6,certificate=r["status"],
        crc32=r["crc"],raw=raw,generation=0)
    require(geom.check(frame)["proposal"]==r["proposal"],"changed candidate")
    return frame

def single(f,geom):
    cam=m.camera(geom)
    data=m.planes(f)
    results={}
    for k in SINGLE:
        cv2.setRNGSeed(472)
        np.random.seed(472)
        r=m.solve(f,geom,k,data)
        if "error" in r:require(r["error"] in ("ValueError","LinAlgError"),r)
        results[k]=r
    return results,data

def reference_pass(xy,cam,blank):
    t0=time.perf_counter()
    try:
        value,ref=reference.solve(xy,cam,blank)
    except m.NUMERIC as e:
        value,ref=dict(box=None,reason=str(e)),None
    return dict(value,ms=(time.perf_counter()-t0)*1000),ref

def paired(a,b,cam):
    t0=time.perf_counter()
    try:
        require(a is not None and b is not None,"missing_view")
        v=reference.pair(a,b,cam,linked=True)
    except (RuntimeError,*m.NUMERIC) as e:
        v=dict(box=None,reason=str(e))
    return dict(v,ms=(time.perf_counter()-t0)*1000)

def process(group,fmt,control):
    receipt=group/"summary.json"
    data=get(receipt)
    require(data["inputs"]==control and control["generated_in_memory"] and
            control["physically_captured"] is False and len(data["frames"])==N,"wrong source")
    raw=[restore(group,r,fmt) for r in data["frames"]]
    result=[]
    cam=m.camera(fmt)
    for j,f in enumerate(raw):
        # The first member of each triplet is the explicitly designated empty
        # image. Scoring and label joins happen after the prediction is sealed.
        single_out,xy=single(f,fmt)
        t=dict(proposal=data["frames"][j]["proposal"],i=j,estimates=single_out,
               source=data["frames"][j]["hash"])
        if j<9 and j%3==0:
            blank=tuple(v.astype("f") for v in xy[:2])
        else:
            t["estimates"]["fixed"],bundle=reference_pass(xy,cam,blank)
            if j<9 and j%3==1:previous=bundle
            if j<9 and j%3==2:t["estimates"]["pair"]=paired(previous,bundle,cam)
        result.append(t)
    return dict(index=data["k"],provenance=sha(receipt),results=result)

def run(tag,groups,out):
    root=folder(tag)
    first=get(root/"group_00/summary.json")
    _,_,fmt,_,_,proof=identity(first["inputs"]["key"])
    versions=deps()
    require(out.isalnum(),"output")
    for k in groups:
        group=root/("group_%02d"%k)
        dst=group/("predictions_"+out+".json")
        if dst.is_file():
            prev=get(dst)
            require(prev["code"]==versions and prev["provenance"]==sha(group/"summary.json"),"changed prediction")
            continue
        print("BEGIN",k,flush=True)
        a=process(group,fmt,proof)
        require(deps()==versions,"solver changed")
        print("PREDICTED",k,store(dst,dict(a,code=versions,synthetic=True)),flush=True)
if __name__=="__main__":
    arg=argparse.ArgumentParser()
    arg.add_argument("series")
    arg.add_argument("out")
    arg.add_argument("--groups",type=int,nargs="+",choices=range(8),default=list(range(8)))
    a=arg.parse_args()
    run(a.series,a.groups,a.out)
