"""Unmodified mOSD learn0..16. Only X,Y,Z may enter the geometry adapter."""
from train_io import ROOT,SIM,OUT,Path,np,sha,store,stamp,require,get
from geometry_v10.support_probe import plane,refine,raised,angle,FAIL
import sys,time,json,hashlib
EXT=ROOT/"datasets_external"
DATA=EXT/"mOSD"/"learn"
sys.path.append(str(EXT))
import inspect_datasets

def pins():
    code=[Path(__file__),ROOT/"software/host_pc/contest_locator_v9.py",ROOT/"software/host_pc/geometry_v10/support_probe.py",
          EXT/"inspect_datasets.py"]
    require(Path(inspect_datasets.__file__).resolve()==code[-1],"reader mismatch")
    return dict(sources={p.name:sha(p) for p in code},raw={p.name:sha(p) for p in files()})

def files():
    for i in range(17):
        p=DATA/f"learn{i}.pcd"
        require(p.resolve().is_relative_to(DATA.resolve()) and p.is_file(),"learn source")
        yield p

def camera(xyz):
    valid=np.isfinite(xyz).all(axis=2)&(xyz[:,:,2]>0)
    y,x=np.nonzero(valid)
    X,Y,Z=xyz[valid].T
    fx,cx=np.polyfit(X[::13]/Z[::13],x[::13],1)
    fy,cy=np.polyfit(Y[::13]/Z[::13],y[::13],1)
    require(400.<min(fx,fy)<=max(fx,fy)<750. and xyz.shape==(480,640,3),"unexpected cloud")
    return dict(fx=fx,fy=fy,cx=cx,cy=cy,baseline_mm=30.4,d_cx=0.),valid

def encode(xyz,valid,cam,wall):
    ok=valid.copy()
    z=xyz[:,:,2].copy()
    if wall:
        injected=(~valid)&(np.arange(len(ok))[:,None]<.42*len(ok))
        ok|=injected
        z[injected]=3500.
    code=np.full(ok.shape,65535,np.uint16)
    q=np.rint(cam["fx"]*cam["baseline_mm"]*64./z[ok])
    code[ok]=np.where((q>0)&(q<6144),q,65535).astype(np.uint16)
    conf=np.where(code!=65535,2,0).astype(np.uint8)
    return code,conf,int(np.count_nonzero(ok&~valid))

def estimate(q,c,cam):
    result={}
    def complete(name,value):
        m=raised(q,c,cam,value["p"],value["sigma_px"])
        result[name]=(value,m)
    try:
        seed=plane(q,c,cam)
        p,sd,_,count,b=seed
        complete("initial",dict(p=p.tolist(),n=(-p/np.linalg.norm(p)).tolist(),b=float(b),sigma_px=float(sd),support=count))
        complete("refit",refine(q,c,cam,seed))
    except FAIL as ex:result["error"]=str(ex) or type(ex).__name__
    return result

def score(pred,xyz,valid,label):
    table=(label>=1)&(label<=9)&valid
    fg=(label>=20)&valid
    scope=table|fg
    require(fg.any() and table.any(),"empty labels")
    t=xyz[table]
    _,base=np.linalg.eigh(np.cov(t.T))
    n=base[:,0]
    if n[1]>0:n=-n
    truth=-float(t.mean(0)@n)
    out={}
    for name,row in pred.items():
        if name=="error":out[name]=row;continue
        result,m=row
        p=np.array(result["n"])
        height=xyz@p+result["b"]
        desk=scope&(np.abs(height)<=6.)
        active=scope&m
        good=np.count_nonzero(active&fg)
        out[name]=dict(result,normal_deg=angle(p,n),offset_mm=abs(result["b"]-truth),
            median_gap_mm=float(np.median(abs(height[table]))),
            desk_iou=float((desk&table).sum()/(desk|table).sum()),
            desk_acc=float(((desk==table)&scope).sum()/scope.sum()),
            foreground_recall=float(good/fg.sum()),foreground_precision=float(good/max(1,active.sum())),
            mask_sha256=hashlib.sha256(m.tobytes()).hexdigest())
    return out

def run():
    start=pins()
    rows={}
    for p in files():
        data=inspect_datasets.load_mosd_pcd(p)
        xyz=np.stack([data[k] for k in ("x","y","z")],axis=2).astype(float)*1000.
        cam,valid=camera(xyz)
        inputs=[encode(xyz,valid,cam,flag) for flag in (False,True)]
        # Finish both predictions before accessing either annotation mask.
        methods=[estimate(q,c,cam) for q,c,_ in inputs]
        a,b=[score(pred,xyz,valid,data["label"]) for pred in methods]
        change={}
        for k in ("initial","refit"):
            if k in a and k in b:
                change[k]=dict(wall_deg=angle(np.array(a[k]["n"]),np.array(b[k]["n"])),
                               noise_ratio=b[k]["sigma_px"]/a[k]["sigma_px"])
        rows[p.stem]=dict(normal=a,wall=b,drift=change,count=inputs[1][2],calibration=cam)
        print(p.stem,[(i,a[i]["normal_deg"]) for i in a if i!="error"],a.get("error"),flush=True)
    require(start==pins() and len(rows)==17,"dataset changed")
    summary={}
    for method in ("initial","refit"):
        cases=[e["normal"][method] for e in rows.values() if method in e["normal"]]
        rows2=[entry["drift"][method] for entry in rows.values() if method in entry["drift"]]
        def stats(data,name):
            x=[t[name] for t in data]
            return {} if not x else dict(mean=float(np.mean(x)),worst_high=float(max(x)),low=float(min(x)),
                                         median=float(np.median(x)))
        scorecard={k:stats(cases,k) for k in ("normal_deg","desk_iou","desk_acc","foreground_recall",
                                       "foreground_precision","median_gap_mm","offset_mm")}
        summary[method]=dict(n=len(cases),paired=len(rows2),**scorecard,
                             wall_deg=stats(rows2,"wall_deg"),noise_ratio=stats(rows2,"noise_ratio"))
        print(method,len(cases),len(rows2),[(k,round(v.get("mean",-1.),6)) for k,v in scorecard.items()],
              summary[method]["wall_deg"])
    return dict(train_only=True,physical_stereo=False,kinect=True,summary=summary,rows=rows,inputs=start)

if __name__=="__main__":
    path=OUT/f"support_{stamp()}.json"
    print(path,store(path,run()))
