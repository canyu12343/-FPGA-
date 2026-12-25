"""Static eight-frame development bursts at each TRAIN pose. Fixed exposure.

The noise-free rendering is used only for sensor simulation. The estimator
receives the two captured images and a matched disparity, never the signal,
the ideal ray distances, the pose, any object mask or labelled dimensions.
"""
from paired_v9 import observations,ROOT,CACHE,Path,save,sha,np,json
from placement_matrix import poses,observation,rgb_luma
from stereo_v6_golden import run_stereo_v6
from confidence_transfer import score as assess
import argparse,gc,psutil,time,shutil,hashlib

BASE=CACHE.parent/"pose_burst"


def pause():
    gc.collect()
    start=time.monotonic()
    while psutil.virtual_memory().available<2250*1024**2:
        if time.monotonic()-start>3600:raise TimeoutError("memory busy")
        time.sleep(5)


def frames(meta,eye,look,reference):
    signal=observation(meta,eye,look,return_signal=True)
    audit=[]
    total=np.zeros(signal.shape,np.uint16)
    motion=0.
    for k in range(8):
        rng=np.random.default_rng(meta["seed"]+11107+eye+109873*k)
        raw=rgb_luma(signal+rng.normal(0.,1.25,signal.shape))
        if k==0 and not np.array_equal(raw,reference):raise ValueError("first sample mismatch")
        audit.append(hashlib.sha256(raw.tobytes()).hexdigest())
        total+=raw
        if k>0:motion=max(motion,float(np.mean(abs(raw.astype('i')-last))))
        last=raw
    if len(set(audit))!=8:raise ValueError("reused noise")
    return np.rint(total/8.).astype('uint8'),audit,motion


def match(images):
    pause()
    result=run_stereo_v6(*images,dmax=96,frac=6,strict_mask=True,strict_c63=True,use_zncc=True)
    return result["ref_q"].copy(),result["ref_conf"].copy()


def snapshot():
    scripts=[Path(__file__).with_name(f+".py") for f in
             ("placement_burst","placement_matrix","confidence_transfer","paired_v9","dev_cache","dev_control")]
    scripts+=sorted((ROOT/"verification/sim_python").glob("*.py"))
    return {p.relative_to(ROOT).as_posix():sha(p) for p in scripts}


def build(name,group):
    assert name.isalnum() and group in ("carton","white")
    folder=BASE/f"{name}_{group}"
    folder.mkdir(exist_ok=False,parents=True)
    before=snapshot()
    save(folder/"sources.json",dict(sources=before,group=group,frames=8,mean="round_even"))
    for f in before:shutil.copyfile(ROOT/f,folder/Path(f).name)
    records=[]
    begin=time.monotonic()
    with (folder/"progress.jsonl").open("x") as output:
        for design,(packet,ideal,meta) in zip(poses(),observations(group)):
            pause()
            assert design["seed"]==meta["seed"] and design["sample"]==meta["scene"]
            i=meta["index"]
            left,h1,m1=frames(design,0,group,packet[0])
            right,h2,m2=frames(design,1,group,packet[1])
            q,conf=match((left,right))
            replay=(left,right,q,dict(**design["cam"],conf_u8=conf))
            quality=assess(replay,ideal,design)
            dst=folder/f"pair_{i:03d}.npz"
            with dst.open("xb") as f:np.savez(f,left=left,right=right,q=q,conf=conf)
            summary=[x for x in quality if x["region"]=="inside" and x["subset"]=="raw"][0]
            row=dict(index=i,source=meta["source"],sha=sha(dst),files=[h1,h2],motion_diff=max(m1,m2),
                     samples=quality)
            records.append(row)
            print(json.dumps(row,allow_nan=False),file=output,flush=True)
            if (i+1)%4==0:print(group,i+1,round(time.monotonic()-begin,1),
                                  "recent raw MAE",round(summary.get("mae",-1),4),flush=True)
            del packet,ideal,left,right,q,conf,replay
    if len(records)!=80 or snapshot()!=before:raise RuntimeError("changed sources or incomplete")
    save(folder/"complete.json",dict(n=len(records),sources=sha(folder/"sources.json"),records=sha(folder/"progress.jsonl")))
    print("PASS",group,"80 placements, 80 first pairs matched, 1280 independent sensor images",flush=True)

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("name")
    ap.add_argument("groups",nargs="+",choices=("white","carton"))
    a=ap.parse_args()
    psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    for g in a.groups:build(a.name,g)
