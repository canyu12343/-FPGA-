"""mOSD learn only. Raw sensor depth and separately labelled controlled perturbations.

No test, validation or real-camera files are read. The function infer cannot
receive instance labels, target tilt, transformations or reference points.
"""
from dev_cache import np,ctl,OUT,sha,save,Path,json
import sys,cv2,psutil,time,argparse,shutil
ROOT=ctl.ROOT
EXT=ROOT/"datasets_external"
BASE=EXT/"mOSD/learn"
sys.path.append(str(EXT))
from inspect_datasets import load_mosd_pcd
from plane_model_v7 import rays_for
from metrology_v6 import fit_parallel_planes
from surface_geometry_v7 import select_support_plane,classify_surface_points,foreground_mask
from observed_cuboid_v9 import support
from observed_support_v9 import estimate,local_valid
KINDS=("native","q6","shallow","gap")
METHODS=("joint_H","v7","v9","finite")


def data(path):
    if path.resolve().parent!=BASE.resolve() or path.name not in {f"learn{i}.pcd" for i in range(25)}:
        raise ValueError("expected mOSD learn box or stacked box")
    d=load_mosd_pcd(path)
    xyz=np.stack([d[k] for k in "xyz"],axis=-1).astype(float)*1000.
    valid=np.isfinite(xyz).all(axis=2)&(xyz[:,:,2]>0)
    y,x=np.nonzero(valid)
    a=xyz[valid][::13]
    fx,cx=np.polyfit(a[:,0]/a[:,2],x[::13],1)
    fy,cy=np.polyfit(a[:,1]/a[:,2],y[::13],1)
    if not np.isfinite([fx,fy,cx,cy]).all() or min(fx,fy)<1:raise ValueError("invalid intrinsics")
    gray=cv2.cvtColor(d["bgr"],cv2.COLOR_BGR2GRAY)
    return xyz,valid,gray,(fx,fy,cx,cy),d["label"]


def view(coords,valid,gray,cam,lab,kind):
    assert kind in KINDS
    H,W=gray.shape
    fx,fy,cx,cy=cam
    rays=rays_for(gray.shape,*cam)
    tag=np.zeros_like(gray,dtype=bool)
    # Geometry and ownership in the z buffer depend only on measured XYZ.
    if kind in ("shallow","gap"):
        a=np.deg2rad(-17.)
        R=np.array([[1.,0.,0.],[0.,np.cos(a),-np.sin(a)],[0.,np.sin(a),np.cos(a)]])
        selected=np.flatnonzero(valid)
        xyz=coords[valid]
        pivot=np.median(xyz,axis=0)
        xyz=(xyz-pivot)@R.T+pivot
        x,y=np.rint(xyz[:,:2]/xyz[:,2:]*[fx,fy]+[cx,cy]).astype(int).T
        inside=(xyz[:,2]>120)&(x>=0)&(x<W)&(y>=0)&(y<H)
        out=y[inside]*W+x[inside]
        idx=np.flatnonzero(inside)
        order=np.lexsort((xyz[idx,2],out))
        keys=out[order]
        winner=order[np.r_[True,keys[1:]!=keys[:-1]]]
        src=selected[idx[winner]]
        dst=out[winner]
        valid=np.zeros_like(valid)
        valid.ravel()[dst]=True
        z=np.zeros(gray.shape)
        z.ravel()[dst]=xyz[idx[winner],2]
        gray2=np.zeros_like(gray)
        gray2.ravel()[dst]=gray.ravel()[src]
        gray=gray2
        lab2=np.zeros_like(lab)
        lab2.ravel()[dst]=lab.ravel()[src]
        lab=lab2
        if kind=="gap":
            # Force a vertical strip of distant wall and a separate missing
            # strip. No foreground or table label is consulted to place them.
            h,w=np.indices(gray.shape)
            tag=(w<W*.18)&(h>H*.12)
            gap=(w>W*.81)&(w<W*.86)
            z[tag]=5400.
            gray[tag]=85
            valid[tag]=True
            valid[gap]=False
            lab[tag|gap]=0
        coords=rays.astype(float)*z[:,:,None]
    else:z=coords[:,:,2]
    fb=fx*30.4
    disp=np.divide(fb,z,out=np.zeros_like(z),where=valid)
    if kind!="native":
        disp=np.rint(disp*64.)/64.
        valid=valid&(disp<96)&(disp>.25)
    table=valid&(lab>=1)&(lab<=9)
    obj=valid&(lab>=20)
    for a in (disp,valid,gray,rays):a.flags.writeable=False
    return (disp,valid,gray,rays,cam),(coords,table,obj,tag)


def infer(packet,mode):
    disp,valid,gray,rays,cam=packet
    wt=valid.astype(float)
    fb=cam[0]*30.4
    if mode=="joint_H":
        p=fit_parallel_planes(disp,valid,valid,wt,*cam,30.4,120,4500,True)
        if not p["valid"]:raise ValueError(p["reject_reason"])
        return p["n"],p["d"],p["mask"]&valid,p["mask"]&valid,float(p["sig_noise"]),None,valid
    if mode=="v7":p=select_support_plane(rays,disp,valid,wt,fb)
    elif mode=="v9":p=support(rays,disp,valid,wt,fb,None)
    elif mode=="finite":
        p=estimate(rays,disp,valid,wt,fb,None)
        valid=local_valid(p,disp,valid)
    else:raise ValueError(mode)
    all_fg=foreground_mask(p,disp,valid,gray)
    try:
        _,obj=classify_surface_points(p,disp,valid,gray)
        reason=None
    except ValueError as e:
        obj=np.zeros_like(valid)
        reason=str(e)
    noise=p["noise"]*p["d"]/np.median(disp[p["mask"]])
    return p["n"],p["d"],obj,all_fg,float(noise),reason,valid


def evaluate(packet,target,method):
    xyz,table,obj,wall=target
    scope=table|obj|wall
    nref=np.linalg.eigh(np.cov(xyz[table].T))[1][:,0]
    res=dict(tilt_deg=float(np.degrees(np.arcsin(abs(nref[2])))),table_px=int(table.sum()),
             object_px=int(obj.sum()),wall_px=int(wall.sum()),visible=int(packet[1].sum()))
    found=all_fg=desk=np.zeros_like(table)
    t0=time.monotonic()
    try:
        n,b,found,all_fg,noise,warning,local=infer(packet,method)
        res.update(angle=float(np.degrees(np.arccos(np.clip(abs(nref@n),0.,1.)))),
                   noise=noise,warning=warning)
        desk=local&(abs(xyz@n+b)<=6.)
    except (ValueError,np.linalg.LinAlgError) as e:res.update(reject=str(e))
    elapsed=1000*(time.monotonic()-t0)
    res.update(ms=elapsed,desk_acc=float(((desk==table)&scope).sum()/scope.sum()),
               desk_iou=float((desk&table).sum()/max(1,((desk|table)&scope).sum())),
               main_recall=float((found&obj).sum()/max(1,obj.sum())),
               all_recall=float((all_fg&obj).sum()/max(1,obj.sum())),
               precision=float((all_fg&obj).sum()/max(1,(all_fg&scope).sum())),
               wall_fg=int((all_fg&wall).sum()),wall_desk=int((desk&wall).sum()))
    return res


def run(name):
    assert name.isalnum()
    folder=OUT/f"mosd_{name}"
    folder.mkdir()
    files=[Path(__file__),EXT/"inspect_datasets.py",*(ROOT/"software/host_pc"/x for x in
           ("metrology_v6.py","plane_model_v7.py","surface_geometry_v7.py","observed_cuboid_v9.py","observed_support_v9.py"))]
    cases=[BASE/f"learn{i}.pcd" for i in range(25)]
    def signature():return {p.relative_to(ROOT).as_posix():sha(p) for p in files+cases}
    before=signature()
    save(folder/"sources.json",before)
    for p in files:shutil.copyfile(p,folder/p.name)
    start=time.monotonic()
    rows=[]
    psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    with (folder/"scenes.jsonl").open("x",encoding="utf8") as f:
        for i,path in enumerate(cases):
            while psutil.virtual_memory().available<1250*1024**2:time.sleep(4)
            src=data(path)
            for kind in KINDS:
                packet,labels=view(*src,kind)
                assert labels[1].sum()>200 and labels[2].sum()>50
                for m in METHODS:
                    row=dict(scene=path.stem,group="boxes" if i<17 else "stacked",kind=kind,method=m,
                             **evaluate(packet,labels,m))
                    print(json.dumps(row,allow_nan=False),file=f,flush=True)
                    rows.append(row)
            print(path.stem,len(rows),round(time.monotonic()-start,2),flush=True)
    assert len(rows)==len(cases)*len(METHODS)*len(KINDS) and signature()==before
    save(folder/"complete.json",dict(n=len(rows),records=sha(folder/"scenes.jsonl"),sources=sha(folder/"sources.json")))
    for group in ("boxes","stacked"):
        for kind in KINDS:
            for mode in METHODS:
                chunk=[r for r in rows if (r["group"],r["kind"],r["method"])==(group,kind,mode)]
                print(group,kind,mode,len(chunk),sum("angle" in r for r in chunk),np.round(
                    [np.mean([r[k] for r in chunk if k in r]) for k in ("angle","desk_iou","all_recall","precision")],4))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    run(p.parse_args().name)
