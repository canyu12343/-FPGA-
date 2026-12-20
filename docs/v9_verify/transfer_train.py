"""Fixed additional *development* controls for a VGA-like camera.

Only TRAIN aspect ratios. Both cameras see the same procedural surfaces.
Each box has a second case with an identical left view: its appearance is
painted on the support, so all apparent creases are flat. All cases survive
in the denominator. No images from a real camera or holdouts are accessed.
"""
import os
for var in ("OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","NUMBA_NUM_THREADS"):os.environ[var]="1"
from dev_cache import ctl,sha,np,Path,json
from datetime import datetime
from placement_matrix import pattern,rgb_luma,trace
from fit_vga_far import save
import argparse,cv2,sys,re,hashlib
ROOT=ctl.ROOT
HERE=Path(__file__).resolve()
SIM=ROOT/".sim_out/v9"
NAMES=("print","plain","parcel")
H,W=480,640


def sources():
    p=[HERE,Path(ctl.__file__),HERE.with_name("dev_cache.py"),HERE.with_name("placement_matrix.py"),
       HERE.with_name("fit_vga_far.py"),*sorted(ctl.TRAIN.glob("*/annotations.json"))]
    return {x.relative_to(ROOT).as_posix():sha(x) for x in p}


def design():
    for k,(sample,original,_) in enumerate(ctl.shapes()):
        for j,z in enumerate((500,1000,2000,3000)):
            rng=np.random.default_rng(421031+31*k+j)
            f=620.52
            cam=dict(fx=f,fy=618.2,cx=318.15,cy=240.8,baseline_mm=30.397,d_cx=-.21)
            # Shape and size remain constant across distance for each parcel.
            dims=original*(.90+.1*((k*3+1)%6))
            scale=float(rng.uniform(.93,1.07))
            center=z*np.r_[rng.uniform(-.066,.066),rng.uniform(-.035,.035),1.]
            yield dict(sample=sample,seed=9005+401*k+j,cam=cam,center=center.tolist(),z=z,dims=dims.tolist(),
                       tilt=float(rng.uniform(19.,43.)),roll=float(rng.uniform(-2.5,2.5)),
                       yaw=float(rng.uniform(5.,85.)),gain=scale,black=float(rng.uniform(-3.,3.)),
                       vertical=float(rng.uniform(-.14,.14)),blur=float(rng.uniform(.62,.98)),
                       diffuse=float(rng.uniform(182.,219.)),azimuth=float(rng.uniform(.6,1.1)))


def pose(m):
    pitch,yaw,roll=np.deg2rad([m["tilt"],m["yaw"],m["roll"]])
    p=np.r_[np.cos(roll),np.sin(roll),0.]
    n=np.r_[np.sin(roll)*np.cos(pitch),-np.cos(roll)*np.cos(pitch),-np.sin(pitch)]
    r=np.cross(n,p)
    axes=np.array([p*np.cos(yaw)+r*np.sin(yaw),r*np.cos(yaw)-p*np.sin(yaw),n])
    half=np.asarray(m["dims"])/2
    c=np.asarray(m["center"])
    b=half[2]-n@c
    if not b>2*half[2] or not np.allclose(axes@axes.T,np.eye(3)):raise ValueError("impossible view")
    return axes,c,half,float(b)


def uv(vertices,cam,eye,dy):
    pts=vertices-[eye*cam["baseline_mm"],0.,0.]
    return pts[:,:2]/pts[:,2:]*[cam["fx"],cam["fy"]]+[cam["cx"]-eye*cam["d_cx"],cam["cy"]+eye*dy]


def outline(m,printed=False):
    axes,c,half,b=pose(m)
    bits=np.indices((2,2,2)).reshape(3,-1).T*2.-1.
    xyz=(bits*half)@axes+c
    if printed:
        # Intersection of the left silhouette rays with the support.
        z=-b/(xyz@axes[2])
        if min(z)<.99999 or max(z)>10:raise ValueError("print not on desk")
        xyz=xyz*z[:,None]
    return xyz


def pair(m,eye):
    cam=m["cam"]
    shape=pose(m)
    axes,center,half,b=shape
    n=axes[2]
    fx,fy=cam["fx"],cam["fy"]
    cx,cy=cam["cx"]-eye*cam["d_cx"],cam["cy"]+eye*m["vertical"]
    ex=eye*cam["baseline_mm"]
    y,x=np.indices((H,W),"f")
    s,t=(x-cx)/fx,(y-cy)/fy
    def inverse(u,v):
        return -(float(n[0])*u+float(n[1])*v+float(n[2]))/(b+ex*n[0])
    floor=inverse(s,t)
    z=1./np.maximum(floor,1./6500.)
    X,Y=s*z+ex,t*z
    rng=np.random.default_rng(m["seed"])
    texture=rng.standard_normal((768,768),dtype=np.float32)
    # Coordinates on two fixed planes. The wall is a competing depth surface.
    ground=109.+18.*pattern(texture,X,z,5.2)+14.*pattern(texture,X,z,17.)
    far=78.+16.*pattern(texture,X,Y,19.)
    ground=np.where(floor>1./6500.,ground,far)
    ink=rng.standard_normal((768,768),dtype=np.float32)
    results=[]
    for name in NAMES:
        printed=name=="print"
        vertices=outline(m,printed)
        corners=uv(vertices,cam,eye,m["vertical"])
        if np.any(corners<3.) or np.any(corners>[W-4,H-4]):raise ValueError("projected silhouette clipped")
        x0,y0=np.floor(corners.min(0)).astype(int)-2
        x1,y1=np.ceil(corners.max(0)).astype(int)+3
        w,h=x1-x0,y1-y0
        v,u=np.indices((3*h,3*w),"f")
        u=((u+.5)/3.+x0-.5-cx)/fx
        v=((v+.5)/3.+y0-.5-cy)/fy
        if printed:
            # Pattern coordinates of the left-eye projection painted on the
            # desk. In the right eye the whole pattern follows desk disparity.
            u+=ex*inverse(u,v)
        mask,_,side,local=trace(u,v,0. if printed else ex,shape)
        a,l,h0=local
        u=a-.36*l
        v=h0+.48*l
        if name=="parcel":
            obj=166.+19.*pattern(ink,u,v,5.4)+17.*pattern(ink,u,v,22.)
            obj-=35.*((abs(l-.45*half[1])<.11*half[1])&(side==2))
        else:obj=m["diffuse"]+1.4*pattern(ink,u,v,5.4)
        az=m["azimuth"]
        obj*=np.where(side==2,1.,np.where(side==0,.7+.19*np.sin(az),.77+.19*np.cos(az))).astype("f")
        raw=ground.copy()
        area=lambda p:cv2.resize(p.astype("f"),(w,h),interpolation=cv2.INTER_AREA)
        sl=np.s_[y0:y1,x0:x1]
        raw[sl]=raw[sl]*(1.-area(mask))+area(obj*mask)
        raw=cv2.GaussianBlur(raw,(9,9),m["blur"])
        noise=np.random.default_rng(m["seed"]+8119+91*eye).normal(0.,1.6,raw.shape).astype("f")
        raw=raw*(1.+.065*s+.06*t)*(m["gain"] if eye else 1.)+noise+eye*m["black"]
        y8=rgb_luma(raw)
        # Match the identity bilinear footprint, not the camera's full valid field.
        y8[-1,:]=0
        y8[:,-1]=0
        results.append(y8)
    if not eye and not np.array_equal(results[0],results[1]):raise ValueError("unpaired flat control")
    if eye and np.array_equal(results[0],results[1]):raise ValueError("no parallax")
    return results


def signature(im):return hashlib.sha256(im.tobytes()).hexdigest()


def audit(folder):
    if folder.resolve().parent!=SIM or not re.fullmatch(r"transfer_train_\d{8}_\d{6}_\d{6}",folder.name):
        raise ValueError("unsupported path")
    manifest=json.loads((folder/"train.json").read_bytes())
    if (manifest["sources"]!=sources() or manifest["design"]!=list(design()) or len(manifest["files"])!=120
            or len(manifest["design"])!=40):raise ValueError("changed design")
    for ix in range(40):
        for name in NAMES:
            file=f"{ix:03d}_{name}.npz"
            entry=manifest["files"][file]
            if sha(folder/file)!=entry["sha256"]:raise ValueError(file)
            with np.load(folder/file,allow_pickle=False) as f:
                if set(f.files)!={"left","right"}:raise ValueError("wrong inputs")
                for side in ("left","right"):
                    a=f[side]
                    if a.dtype!=np.uint8 or a.shape!=(H,W) or signature(a)!=entry[side]:raise ValueError("wrong pixels")
        a,b=[manifest["files"][f"{ix:03d}_{n}.npz"] for n in NAMES[:2]]
        if a["left"]!=b["left"] or a["right"]==b["right"]:raise ValueError("missing paired print")
    return manifest


def generate():
    plan=list(design())
    for m in plan:
        for flat in (True,False):
            p=outline(m,flat)
            for eye in [0,1]:
                uv0=uv(p,m["cam"],eye,m["vertical"])
                if np.any(uv0<3.) or np.any(uv0>[W-4,H-4]):raise ValueError("clipped")
    d=SIM/("transfer_train_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    d.mkdir()
    print(d,flush=True)
    hs=sources()
    files={}
    for i,m in enumerate(plan):
        left,right=pair(m,0),pair(m,1)
        for name,l,r in zip(NAMES,left,right,strict=True):
            f=d/f"{i:03d}_{name}.npz"
            with f.open("xb") as handle:np.savez(handle,left=l,right=r)
            files[f.name]=dict(sha256=sha(f),left=signature(l),right=signature(r))
        if i%4==3:print(datetime.now(),len(files),flush=True)
    save(d/"train.json",dict(train_only=True,physical=False,sources=hs,design=plan,files=files))
    return d


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--check",type=Path)
    args=cli.parse_args()
    cv2.setNumThreads(1)
    d=args.check or generate()
    result=audit(d)
    print("PASS paired camera transfer TRAIN",d,len(result["files"]),sha(d/"train.json"))

