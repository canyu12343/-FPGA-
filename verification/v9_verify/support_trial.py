"""Alignment diagnostics. Training captures only, no inferred shape enters the support fit."""
from paired_v9 import observations,np,json,ROOT,OUT,sha,save,GROUPS
from face_optics_trial import inputs
from support_warp_v9 import align
import support_warp_v9 as warp
from pathlib import Path
import argparse,psutil,time,shutil


def check():
    rng=np.random.default_rng(504)
    cam=(1172.,1140.,640.,360.,30.4,.1875)
    z=np.array([.2,15.,11.7,.08,.99,1.0])
    ray=np.c_[rng.normal(0,.27,(240,2)),np.ones(240)]
    p=(rng.random((240,5,5))*200,rng.random((240,5,5))*200,ray,np.rint(ray@z[:3]+cam[-1]))
    f=lambda v:warp.evaluate(v,p,cam)
    res,j=f(z)
    e=[]
    for k,unit in enumerate(np.eye(6)):
        step=1e-6
        num=(f(z+unit*step)[0]-f(z-unit*step)[0])/(2.*step)
        e.append(np.max(abs(num-j[:,k])/(1+abs(num))))
    assert max(e)<.00001,e
    print("PASS 1440 symmetric stereo Jacobian entries",max(e))


def actual(packet,seed):
    l,r,d,c=packet
    cam=tuple(c[k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    n,b,sd=seed["normal"],seed["pose"]["plane_d"],seed["pose"]["desk_noise_px"]
    return align(l,r,d,6,c.get("conf_u8"),cam,n,b,sd)


def compare(n,b,cam,meta):
    n=np.asarray(n,dtype=float)
    pitch=np.deg2rad(meta["pitch"])
    nt=np.array([0.,-np.cos(pitch),-np.sin(pitch)])
    ray=np.array([meta.get("du",0)/cam["fx"],meta.get("dv",0)/cam["fy"],1.])
    ref=meta["truth"][2]*.5-meta["z"]*(ray@nt)
    return dict(angle=float(np.degrees(np.arccos(np.clip(np.dot(nt,n),-1.,1.)))),
                offset=float(b-ref),desk_px=float(cam["fx"]*cam["baseline_mm"]*(nt/ref-n/b)@ray),
                support_error=float(b-ref+meta["z"]*(np.array(n)-nt)@ray))


def run(name,group):
    assert name.isalnum()
    path=OUT/f"support_{name}_{group}"
    path.mkdir()
    files=[Path(__file__),Path(warp.__file__),Path(__file__).with_name("face_optics_trial.py")]
    src={p.relative_to(ROOT).as_posix():sha(p) for p in files}
    save(path/"sources.json",src)
    for p in files:shutil.copyfile(p,path/p.name)
    records=[]
    with (path/"scenes.jsonl").open("x") as f:
        for packet,seed,meta,old in inputs(group,"m"):
            while psutil.virtual_memory().available<1150*1024**2:time.sleep(4)
            row=dict(index=meta["index"],source=meta["source"],pitch=meta["pitch"],z=meta["z"])
            if seed is None:row.update(reject="no_seed")
            else:
                row["start"]=compare(seed["normal"],seed["pose"]["plane_d"],packet[3],meta)
                try:
                    n,b,info=actual(packet,seed)
                    row.update(plane_n=n.tolist(),plane_d=b,info=info,dy_error=info["vertical_px"]-meta.get("epiy",0),
                               end=compare(n,b,packet[3],meta))
                except (ValueError,np.linalg.LinAlgError) as exc:row.update(reject=str(exc))
            print(json.dumps(row,allow_nan=False),file=f,flush=True)
            records.append(row)
    assert all(sha(ROOT/k)==v for k,v in src.items())
    save(path/"complete.json",dict(n=len(records),records=sha(path/"scenes.jsonl"),sources=sha(path/"sources.json")))
    for k in ("start","end"):
        vals=np.array([[r[k][a] for a in ("angle","offset","desk_px","support_error")] for r in records if "end" in r])
        if len(vals):print(group,k,len(vals),np.round(np.median(abs(vals),axis=0),5),np.round(np.percentile(abs(vals),90,axis=0),5))
    import collections
    print(group,collections.Counter(r["reject"] for r in records if "reject" in r))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("name",nargs="?")
    a=p.parse_args()
    check()
    if a.name:
        psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
        for g in ("carton","white","photo","texture","near_vga"):run(a.name,g)

