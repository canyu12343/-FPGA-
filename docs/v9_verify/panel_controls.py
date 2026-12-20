"""New *development* controls for coupled calibration and sensor perturbations.
Only the ten Parcel3D training proportions are used. These paired images are
synthetic and must not be included in any held-out or field denominator.
"""
from transfer_train import (ROOT,SIM,NAMES,pose,outline,uv,ctl,Path,sha,json,save,np,
                            datetime,cv2,pair,sources as original,signature)
from object_gold import golden,check,hashes as gold_sources
import time,re,psutil,argparse,gc
HERE=Path(__file__).resolve()
CAM=dict(fx=611.4,fy=614.6,cx=320.7,cy=239.9,d_cx=.27,baseline_mm=30.397)


def assumptions():
    # Both offsets are engineering stress cases. Neither is measured on an OV5640.
    return dict(nominal=CAM,offset=dict(CAM,fx=CAM["fx"]*1.002,fy=CAM["fy"]*.998,
                                        cx=CAM["cx"]+.45,cy=CAM["cy"]-.35,
                                        baseline_mm=CAM["baseline_mm"]+.045,d_cx=CAM["d_cx"]+.04))


def paths():
    return {**original(),**gold_sources(),HERE.relative_to(ROOT).as_posix():sha(HERE)}


def plan():
    for k,(name,dims,_) in enumerate(ctl.shapes()):
        size=dims*(.85+.5*((k*7+3)%10)/9.)
        for j,z in enumerate([500,1000,2000,3000]):
            seed=141631+337*k+7*j
            g=np.random.default_rng(seed)
            center=z*np.r_[g.uniform(-.077,.077),g.uniform(-.033,.033),1.]
            m=dict(sample=name,seed=seed,cam=CAM,dims=size.tolist(),z=z,center=center.tolist(),
                   yaw=float(g.uniform(2.,88.)),roll=float(g.uniform(-3.,3.)),
                   tilt=float(g.uniform(17.,30.) if (k+j)%2 else g.uniform(30.,55.)),
                   vertical=float(g.uniform(-.25,.25)),gain=float(g.uniform(.90,1.10)),
                   black=float(g.uniform(-5.,5.)),blur=float(g.uniform(.72,1.21)),
                   diffuse=float(g.uniform(166.,223.)),azimuth=float(g.uniform(.35,1.4)))
            # Both the printed control and the parcel have to be in view.
            # This is an optical construction check, before any raster or inference.
            for prism in (True,False):
                xyz=outline(m,prism)
                for e in (0,1):
                    pts=uv(xyz,CAM,e,m["vertical"])
                    if np.any(pts<3) or np.any(pts>[636.,476.]):raise ValueError("clipped capture")
            yield m


def simulate(m,eye):
    data=pair(m,eye)
    rng=np.random.default_rng(m["seed"]+76121+eye*113)
    # Unmodelled sensor variation. No geometry label is used to localize a perturbation.
    y,x=np.ogrid[-1.:1.:480j,-1.:1.:640j]
    shading=(1.-.055*(x*x+y*y)+rng.uniform(-.05,.05)*x).astype("f")
    response=rng.normal(0.,1.7,(480,640)).astype("f")+rng.normal(0.,.55,(480,1)).astype("f")
    gamma=float(rng.uniform(.96,1.04))
    lens=np.clip(np.rint((np.arange(256)/255.)**gamma*255.),0,255).astype("u1")
    for image in data:
        a=cv2.LUT(image,lens)
        a=np.clip(np.rint(a*shading+response),0.,255.).astype("u1")
        a[-1,:]=0;a[:,-1]=0
        yield a


def raw(dir,name):
    with np.load(dir/name,allow_pickle=False) as f:
        check(set(f.files)=={"left","right","q","conf"},"bad raster members")
        t=tuple(f[k] for k in ("left","right","q","conf"))
    check(all(x.shape==(480,640) and x.dtype==d for x,d in zip(t,("u1","u1","<u2","u1"))),"bad rasters")
    return t


def wait_memory():
    gc.collect()
    start=time.monotonic()
    while psutil.virtual_memory().available<1850*1024**2:
        if time.monotonic()-start>3600:raise RuntimeError("waiting for spare RAM")
        time.sleep(12.)


def make(d):
    design=list(plan())
    before=paths()
    files={}
    for i,m in enumerate(design):
        wait_memory()
        L=list(simulate(m,0))
        R=list(simulate(m,1))
        check(np.array_equal(L[0],L[1]) and not np.array_equal(R[0],R[1]),"flat comparison")
        for j,kind in enumerate(NAMES):
            wait_memory()
            left,right=L[j],R[j]
            q,c=golden(dict(left=left,right=right))
            file=d/f"{i:03d}_{kind}.npz"
            with file.open("xb") as f:np.savez(f,left=left,right=right,q=q,conf=c)
            files[file.name]=dict(sha256=sha(file),left=signature(left),right=signature(right))
        if i%4==3:print(datetime.now(),len(files),flush=True)
    check(paths()==before,"changed renderer")
    save(d/"scene.json",dict(train_only=True,physical=False,design=design,assumptions=assumptions(),
                            sources=before,files=files))


def audit(folder):
    check(folder.resolve().parent==SIM and re.fullmatch(r"panel_controls_\d{8}_\d{6}_\d{6}",folder.name),"unknown controls")
    r=json.loads((folder/"scene.json").read_bytes())
    check(r["train_only"] and not r["physical"] and r["design"]==list(plan()) and len(r["files"])==120
          and r["sources"]==paths() and r["assumptions"]==assumptions(),"unknown development set")
    for i in range(40):
        for k in NAMES:
            name=f"{i:03d}_{k}.npz"
            rec=r["files"][name]
            l,q,_,_=raw(folder,name)
            check(rec["sha256"]==sha(folder/name) and rec["left"]==signature(l) and
                  rec["right"]==signature(q),"input mismatch")
        a,b=[r["files"][f"{i:03d}_{k}.npz"] for k in NAMES[:2]]
        check(a["left"]==b["left"] and a["right"]!=b["right"],"unpaired")
    return r


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--check",type=Path)
    args=parser.parse_args()
    cv2.setNumThreads(1)
    if args.check:d=args.check
    else:
        d=SIM/("panel_controls_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        d.mkdir()
        print(d,flush=True)
        make(d)
    audit(d)
    print("PASS calibration controls",d,sha(d/"scene.json"))
