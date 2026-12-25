"""Check halfspaces against a separate ray/box slab renderer. Train development only."""
import argparse,shutil,time,psutil
from paired_v9 import observations,np,json,ROOT,OUT,sha,save,score
import cv2
from pathlib import Path
from placement_matrix import poses,box,trace
from silhouette_v71 import rot
import solid_measure_v9 as solid


def check():
    rng=np.random.default_rng(5182)
    count=visible=0
    worst=0.
    for meta in poses():
        shape=box(meta)
        axes,center,half,b=shape
        cam=tuple(meta["cam"][k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
        fb=cam[0]*cam[4]
        n=axes[2]
        u=np.cross(n,[1.,0.,0.])
        basis=np.column_stack((u,np.cross(n,u)))
        q=np.r_[center@basis,np.arctan2(axes[0]@basis[:,1],axes[0]@basis[:,0]),half*2]
        np.testing.assert_allclose(axes[:2].T,basis@rot(q[2]))
        near,far=solid.planes(q,fb,n,b,basis)
        ray=np.c_[center[:2]/center[2]+rng.uniform(-1.,1.,(800,2))*(half.max()*1.8/center[2]),np.ones(800)]
        inside,d,_,_=trace(ray[:,0],ray[:,1],0,shape)
        obs=np.min(ray@near.T,axis=1)
        raster=solid.projected_margin(near,far,cam,ray,0)>=0
        assert np.array_equal(inside,raster)
        if inside.any():
            worst=max(worst,max(abs(obs[inside]-fb/d[inside])))
        for threshold in (.02,.2):
            chosen=solid.projected_margin(near,far,cam,ray,threshold)>=0
            assert np.array_equal(chosen,inside&((obs+fb*(ray@n)/b)>threshold))
            tr=threshold+np.sin(np.arange(len(ray)))*.007
            chosen=solid.projected_margin(near,far,cam,ray,tr)>=0
            assert np.array_equal(chosen,inside&((obs+fb*(ray@n)/b)>tr))
        visible+=int(inside.sum())
        count+=len(inside)
    assert worst<1.e-5,worst
    print("PASS independent slab comparison",count,"rays",visible,"hits","4 thresholds",worst)


def run(name,group):
    folder=OUT/f"solid_{name}_{group}"
    folder.mkdir()
    files=[Path(__file__),Path(solid.__file__),Path(__file__).with_name("paired_v9.py"),
           ROOT/"software/host_pc/observed_cuboid_v9.py",ROOT/"software/host_pc/surface_geometry_v7.py"]
    sig={p.relative_to(ROOT).as_posix():sha(p) for p in files}
    save(folder/"sources.json",dict(sources=sig,group=group))
    for p in files:shutil.copyfile(p,folder/p.name)
    ideal=group=="ideal"
    rows=observations("carton" if ideal else group)
    other=observations("white") if ideal else None
    progress=np.zeros(3,dtype=int)
    start=time.monotonic()
    with (folder/"scenes.jsonl").open("x",encoding="utf8") as output:
        for packet,exact,meta in rows:
            while psutil.virtual_memory().available<1200*1024**2:time.sleep(3)
            if ideal:
                _,second,meta2=next(other)
                if meta["index"]!=meta2["index"] or not np.array_equal(exact,second):raise ValueError("different geometry")
                data,cam=exact,{k:v for k,v in packet[3].items() if k!="conf_u8"}
                meta=dict(meta,appearance="ideal")
                meta.pop("mae");meta.pop("fraction")
            else:data,cam=packet[2:]
            t=time.perf_counter()
            try:result=solid.diagnostic(data,**cam)
            except (ValueError,cv2.error,np.linalg.LinAlgError) as e:result=dict(valid=False,release=False,reason=str(e))
            result.update(method="solid",ms=(time.perf_counter()-t)*1000)
            row=score(result,meta)
            progress+=[1,result["valid"],row["passed"]]
            print(json.dumps(row,allow_nan=False),file=output,flush=True)
            if progress[0]%8==0:print(group,progress,round(time.monotonic()-start,1),flush=True)
    assert all(sha(ROOT/k)==v for k,v in sig.items())
    save(folder/"complete.json",dict(counts=progress.tolist(),records=sha(folder/"scenes.jsonl"),sources=sha(folder/"sources.json")))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name",nargs="?")
    a=p.parse_args()
    check()
    if a.name:
        assert a.name.isalnum()
        psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
        for g in ("ideal","carton","white"):run(a.name,g)
