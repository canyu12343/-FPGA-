"""Compare 8-frame U8 fusion before matching with constrained Q6 median after.
Only 10 train shapes, same 40 development views as the single paper test.
Each frame independently samples read noise. No geometry is fitted here.
"""
import argparse,gc,sys,time,psutil
from dev_cache import ctl,CACHE,np,json,save,sha,Path,get
from temporal_v7 import fuse_depth
from stereo_v6_golden import run_stereo_v6

ROOT=ctl.ROOT
STORE=CACHE.parent/"bursts_train"


def snapshot():
    scripts=[Path(__file__),Path(ctl.__file__),Path(ctl.parcel.__file__),ROOT/"software/host_pc/temporal_v7.py"]
    scripts+=sorted((ROOT/"verification/sim_python").glob("*.py"))
    return {str(f.relative_to(ROOT)):sha(f) for f in scripts}


def wait_for_memory():
    gc.collect()
    t=time.monotonic()
    while psutil.virtual_memory().available<1750*1024**2:
        if time.monotonic()-t>2700:raise TimeoutError("system is busy")
        time.sleep(5)


def match(pair):
    wait_for_memory()
    result=run_stereo_v6(*pair,dmax=96,frac=6,strict_mask=True,strict_c63=True,use_zncc=True)
    return result["ref_q"].copy(),result["ref_conf"].copy()


def build(name):
    if not name.isalnum():raise ValueError("name")
    dest=STORE/name
    dest.mkdir(exist_ok=False,parents=True)
    try:psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    except (AttributeError,psutil.AccessDenied):pass
    data=CACHE/"photo/cases.json"
    parent=sha(data)
    fixed=snapshot()
    cases=json.loads(data.read_text())
    allowed={scene for scene,_,_ in ctl.shapes()}
    assert cases["group"]=="photo" and len(cases["rows"])==40
    save(dest/"start.json",dict(origin=parent,source=fixed,frames=8,group="photo"))
    begin=time.monotonic()
    rows=[]
    for ix,entry in enumerate(cases["rows"]):
        meta=entry["info"]
        assert meta["scene"] in allowed
        wait_for_memory()
        l,r,q,cam=get("photo",entry)
        args=(np.array(meta["truth"]),meta["z"],meta["pitch"],meta["yaw"])
        shots=np.array([ctl.render(*args,appearance="paper",variant="observation",shot=j) for j in range(8)])
        if not np.array_equal(shots[0],np.stack((l,r))):raise ValueError("single frame mismatch")
        # Raw geometry and evaluation dimensions never enter the matcher.
        depths=[q]
        for shot in shots[1:]:
            depth,conf=match(shot)
            depths.append(depth)
        fused,motion,post=fuse_depth(shots,depths,return_pair=True)
        pre,pre_conf=match(fused)
        path=dest/f"burst_{ix:03d}.npz"
        with path.open("xb") as f:np.savez(f,left=fused[0],right=fused[1],pre=pre,pre_conf=pre_conf,
                                         post=post,post_conf=conf)
        counts=[int(((d>0)&(d<65535)).sum()) for d in (q,pre,post)]
        rows.append(dict(index=ix,sha256=sha(path),motion=motion,n_valid=counts))
        print(ix+1,counts,round(time.monotonic()-begin,1),flush=True)
    assert snapshot()==fixed and parent==sha(data)
    save(dest/"manifest.json",dict(parent=parent,start=sha(dest/"start.json"),rows=rows))
    print("PASS 40 train paper scenes, 8 ordered pairs per view, same first frame and full D96 Q6 ZNCC11")


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("name")
    build(ap.parse_args().name)
