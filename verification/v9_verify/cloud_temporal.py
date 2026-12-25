"""Frozen TRAIN simulation task. No camera input, I/O device, credential or network."""
from pathlib import Path
import argparse,sys,os,hashlib,json
for k in ("OPENBLAS_NUM_THREADS","OMP_NUM_THREADS","MKL_NUM_THREADS","NUMBA_NUM_THREADS"):os.environ[k]="1"
HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE/"software/host_pc"),str(HERE/"verification/sim_python")]
import numpy as np
if os.name=="nt" and sys.flags.no_user_site:
    import site
    sys.path.append(site.getusersitepackages())
import cv2,scipy,numba
from projections import observation,rgb_luma
from stereo_v6_golden import run_stereo_v6
from temporal_order_v9 import experiment
from udp_contest_v9 import reliable
from metrology_v9 import measure_box_v9
from support_refit_v9 import diagnostic
from contest_precision_v9 import screen
from contest_decision_v9 import decide,verify


def check(q,reason):
    if not q:raise ValueError(reason)


def checksum(b):return hashlib.sha256(b).hexdigest()
def enc(a):return json.dumps(a,sort_keys=True,separators=(",",":"),allow_nan=False).encode()
def stamp(arr):return checksum(np.ascontiguousarray(arr).tobytes())


def plan():
    job=json.loads((HERE/"job.json").read_bytes())
    check(job["source"]=="synthetic_train_only","unexpected job")
    for name,digest in job["files"].items():
        p=(HERE/name).resolve(strict=True)
        check(HERE in p.parents and checksum(p.read_bytes())==digest,"source mismatch")
    return json.loads((HERE/"poses.json").read_bytes())


def exposure(m,look):
    # Render two noise-free surfaces once, then expose eight independent pairs.
    signal=[observation(m,e,look,return_signal=True) for e in (0,1)]
    frames=np.array([[rgb_luma(v+np.random.default_rng(m["seed"]+11107+e+109873*i).normal(0.,1.25,v.shape))
                      for e,v in enumerate(signal)] for i in range(8)])
    check(frames.shape==(8,2,480,640) and len(set(map(stamp,frames)))==8,"different noise")
    return frames


def match(pair):
    s=run_stereo_v6(*pair,dmax=96,frac=6,strict_mask=True,strict_c63=True,use_zncc=True)
    q,c=s["ref_q"],s["ref_conf"]
    return np.where(reliable(q,c),q,65535).astype("<u2"),c.copy()


def solve(pair,q,c,cam):
    # Only observed views, Q6, camera and confidence enter the estimator.
    try:
        first=measure_box_v9(*pair,q,conf_u8=c,numeric="cached",**cam)
        ans=dict(reason=first.get("reject_reason","no_geometry"))
        if first.get("valid"):ans.update(initial=[float(first[k]) for k in ("L_mm","W_mm","H_mm")])
        test=screen(first,q.shape)
        if "reason" in test:return dict(ans,reason=test["reason"])
        stage=diagnostic(*pair,q,c,cam,first)
        fit,quality=decide(first,stage,cam,q.shape)
        if fit is None:return dict(ans,reason=quality["reason"])
        dims=[float(fit[k]) for k in ("L_mm","W_mm","H_mm")]
        verify(quality,dims,cam)
        return dict(initial=ans["initial"],released=dims)
    except (ValueError,np.linalg.LinAlgError,cv2.error,FloatingPointError) as e:
        return dict(reason=str(e) or type(e).__name__)


def predict(frames,cam):
    q,c=map(np.stack,zip(*(match(pair) for pair in frames)))
    raw={ "last":(frames[-1],q[-1],c[-1]) }
    motion=None
    try:
        pair,motion,base,choice=experiment(frames,q)
        check(np.array_equal(choice!=65535,base!=65535),"different support")
        conf=np.where(base==65535,0,c[-1]).astype("u1")
        raw["upper"]=pair,base,conf
        raw["central"]=pair,choice,conf
    except ValueError as e:
        if str(e) not in ("exposure_step","local_motion","global_motion"):raise
        motion=str(e)
    # Diagnostic only. Pre-match fusion is not deployed on the FPGA.
    pre=np.rint(frames.mean(axis=0)).astype("u1")
    raw["pre"]=pre,*match(pre)
    stats={}; depth={}
    for key,(pair,d,flags) in raw.items():
        depth[key]=d
        stats[key]=dict(q=stamp(d),valid=int((d!=65535).sum()),fit=solve(pair,d,flags,cam))
    return dict(input=stamp(frames),q=stamp(q),conf=stamp(c),motion=motion,methods=stats),depth


def errors(arr,d,mask):
    ok=mask&(arr!=65535)
    t=arr[ok]/64.-d[ok]
    return dict(n=int(len(t)),signed=float(np.mean(t)) if len(t) else None,
                mae=float(np.mean(abs(t))) if len(t) else None,
                hits=int(np.count_nonzero(abs(t)<=.25)))


def one(i,item):
    m,look=item["design"],item["finish"]
    frames=exposure(m,look)
    out,depth=predict(frames,m["cam"].copy())
    seal=checksum(enc(out))
    # Ground truth is only used *after* output has been sealed.
    l,z,fg,clipped=observation(m,0,look)
    check(np.array_equal(frames[0,0],l),"scene recreation")
    actual=m["cam"]["fx"]*m["cam"]["baseline_mm"]/z.astype(float)+m["cam"]["d_cx"]
    scores={k:errors(a,actual,fg) for k,a in depth.items()}
    if "central" in depth:
        use=fg&(depth["upper"]!=65535)
        diff=depth["central"][use].astype("i4")-depth["upper"][use].astype("i4")
        change=[int(v) for v in (np.sum(diff<0),np.sum(diff==0),np.sum(diff>0),np.sum(diff))]
    else:change=None
    return dict(id=i,seal=seal,output=out,scores=scores,change=change,pixels=int(fg.sum()),cropped=bool(clipped))


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--out",required=True,type=Path)
    ap.add_argument("--take",type=int,default=0)
    ap.add_argument("--resume",action="store_true")
    opt=ap.parse_args()
    cv2.setNumThreads(1)
    items=plan()
    if opt.take:items=items[:opt.take]
    folder=opt.out.resolve()
    folder.mkdir(exist_ok=opt.resume)
    name=checksum((HERE/"job.json").read_bytes())
    setup=dict(job=name,n=len(items),python=list(sys.version_info[:3]),numpy=np.__version__,
               scipy=scipy.__version__,cv2=cv2.__version__,numba=numba.__version__,mode="TRAIN",physical=False)
    state=folder/"run.json"
    if not state.exists():
        with state.open("xb") as f:f.write(enc(setup))
    check(json.loads(state.read_bytes())==setup,"resume settings")
    records=[]
    for i,item in enumerate(items):
        f=folder/("%03d.json"%i)
        if not f.is_file():
            rec=one(i,item)
            tmp=folder/("%03d.new"%i)
            tmp.write_bytes(enc(rec))
            tmp.replace(f)
        r=json.loads(f.read_bytes())
        check(r["id"]==i and r["seal"]==checksum(enc(r["output"])),"prediction mismatch")
        records.append(r)
        if (i+1)%5==0 or not i:print(i+1,len(items),flush=True)
    check(plan()[:len(items)]==items,"changed source")
    dest=folder/"result.json"
    buf=enc(dict(setup=setup,rows=records))
    if not dest.exists():
        with dest.open("xb") as f:f.write(buf)
    check(dest.read_bytes()==buf,"unexpected report")
    print("PASS",dest,checksum(buf),len(records))


if __name__=="__main__":main()
