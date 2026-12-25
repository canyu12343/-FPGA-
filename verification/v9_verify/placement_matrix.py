"""Development-only placement & lighting stress suite. Only reads Parcel3D/train
aspect ratios. Measured hardware accuracy cannot be inferred from the suite.
The helpers used by the renderer and the optical fitter share no projection code.
"""
from dev_cache import ctl, CACHE, save, sha, Path, np, json
import argparse, psutil, time, gc, shutil
import cv2
from stereo_v6_golden import run_stereo_v6

STORE=CACHE.parent/"pose_train"
TYPES=("carton","white")

def poses():
    for i,(sample,dims,_) in enumerate(ctl.shapes()):
        for scale,z in ((480,500),(480,1000),(720,2000),(720,3000)):
            for view in range(2):
                seed=512816+i*373+z*5+view
                rng=np.random.default_rng(seed)
                w,h,f=(640,480,586.) if scale==480 else (1280,720,1172.)
                cam=dict(fx=f,fy=f,cx=w*.5-2.25,cy=h*.5+1.5,baseline_mm=30.4,d_cx=.1875)
                yield dict(sample=sample,dims=dims.tolist(),z=z,pitch=(17.,37.)[view],seed=seed,size=[w,h],cam=cam,
                           yaw=float(rng.uniform(3,87)),du=float(w*rng.uniform(-.115,.115)),
                           dv=float(h*rng.uniform(-.07,.07)),blur=float(rng.uniform(.62,1.10)),
                           gain=float(rng.uniform(.96,1.04)),epiy=float(rng.uniform(-.10,.10)))


def box(meta):
    c=meta["cam"]
    a,t=np.deg2rad([meta["pitch"],meta["yaw"]])
    n=np.array([0.,-np.cos(a),-np.sin(a)])
    right=np.array([1.,0.,0.])
    forward=np.cross(n,right)
    basis=np.stack((right*np.cos(t)+forward*np.sin(t),-right*np.sin(t)+forward*np.cos(t),n))
    center=meta["z"]*np.array([meta["du"]/c["fx"],meta["dv"]/c["fy"],1.])
    half=np.array(meta["dims"])*.5
    b=half[2]-n@center
    if b<=2*half[2] or not np.allclose(basis@basis.T,np.eye(3)):raise ValueError("unsupported pose")
    return basis,center,half,b


def trace(x,y,eye,shape):
    """Ray / oriented box slab intersection. x,y normalized pixel centres."""
    axes,center,half,_=shape
    p=axes@(np.array([eye,0,0])-center)
    near=np.full(x.shape,-np.inf,"f")
    far=-near
    face=np.zeros(x.shape,"uint8")
    directions=[]
    for k,(a,b,c) in enumerate(axes):
        v=float(a)*x+float(b)*y+float(c)
        v=np.where(abs(v)>1.e-8,v,np.float32(1.e-8))
        directions.append(v)
        a1=float(-half[k]-p[k])/v
        b1=float(half[k]-p[k])/v
        t=np.minimum(a1,b1)
        face[t>near]=k
        near=np.maximum(near,t)
        far=np.minimum(far,np.maximum(a1,b1))
    visible=(near<=far)&(near>0)
    near=np.where(visible,near,0.)
    uvw=[v*near+float(z) for v,z in zip(directions,p)]
    return visible,near,face,uvw


def pattern(tile,x,y,pitch):
    return cv2.remap(tile,(x/pitch).astype("f"),(y/pitch).astype("f"),cv2.INTER_CUBIC,borderMode=cv2.BORDER_WRAP)


def rgb_luma(g):
    # The same quantization as the achromatic RGB565 camera bus, before the
    # two red/blue and one green combinations in vga_store_v9.
    z=np.clip(np.rint(g),0,255).astype("uint16")
    rb=(z&248)|(z>>5)
    green=(z&252)|(z>>6)
    return ((rb+green)//2).astype("uint8")


def observation(meta,eye,texture,ss=4,*,return_signal=False):
    c=meta["cam"]
    w,h=meta["size"]
    f=c["fx"]
    cx=c["cx"]-eye*c["d_cx"]
    cy=c["cy"]+eye*meta["epiy"]
    ex=eye*c["baseline_mm"]
    m=box(meta)
    axes,center,half,b=m
    n=axes[2]
    corners=(np.indices((2,2,2)).reshape(3,-1).T*2.-1.)*half@axes+center-[ex,0.,0.]
    uv=f*corners[:,:2]/corners[:,2:]+[cx,cy]
    low=np.floor(uv.min(axis=0)).astype(int)-3
    high=np.ceil(uv.max(axis=0)).astype(int)+4
    x0,y0=np.maximum(low,0)
    x1,y1=np.minimum(high,[w,h])
    clipped=bool(np.any(uv<1) or np.any(uv>=[w-1,h-1]))
    if x1<=x0 or y1<=y0:raise ValueError("no_box_in_view")
    yy,xx=np.indices((h,w),dtype="f")
    x,y=(xx-cx)/f,(yy-cy)/f
    plane=-(float(n[1])*y+float(n[2]))/float(b)
    wall=1./6000.
    z=(1./np.maximum(plane,wall)).astype("f")
    rng=np.random.default_rng(meta["seed"])
    tile=rng.standard_normal((512,512),dtype=np.float32)
    xx=x*z+ex
    zz=float(n[1])*(-z)+float(n[2])*(y*z)
    desk=112.+25.*pattern(tile,xx,zz,6.)+14.*pattern(tile,xx,zz,25.)
    # A distinct wall supplies a deep negative tail at the shallow angle.
    desk=np.where(plane>wall,desk,79.+14.*pattern(tile,xx,y*z,27.))
    crop=np.s_[y0:y1,x0:x1]
    vis,depth,face,_=trace(x[crop],y[crop],ex,m)
    z[crop]=np.where(vis,depth,z[crop])
    mask=np.zeros((h,w),bool)
    mask[crop]=vis
    hh,ww=y1-y0,x1-x0
    iy,ix=np.indices((hh*ss,ww*ss),dtype="f")
    u=((ix+.5)/ss-.5+x0-cx)/f
    v=((iy+.5)/ss-.5+y0-cy)/f
    occ,_,side,(a0,a1,a2)=trace(u,v,ex,m)
    tile=rng.standard_normal((512,512),dtype=np.float32)
    u=a0+.53*a1
    v=a2+.37*a1
    if texture=="carton":
        obj=175.+14.*pattern(tile,u,v,5.)+12.*pattern(tile,u,v,13.)
        # The printed stripe is inside the object, deliberately near one edge.
        obj-=40.*((abs(a1+.54*half[1])<.14*half[1]) & (side==2))
    elif texture=="white":
        obj=209.+2.*pattern(tile,u,v,6.)
    else:raise ValueError(texture)
    obj*=np.where(side==2,1.,np.where(side==0,.82,.90)).astype("f")
    area=lambda values:cv2.resize(values.astype("f"),(ww,hh),interpolation=cv2.INTER_AREA)
    alpha=area(occ)
    desk[crop]=desk[crop]*(1-alpha)+area(obj*occ)
    image=cv2.GaussianBlur(desk,(9,9),meta["blur"])
    noise=np.random.default_rng(meta["seed"]+11107+eye)
    signal=image*(1.+.08*x-.04*y)*(meta["gain"] if eye else 1.)
    if return_signal:return signal
    image=signal+noise.normal(0.,1.25,(h,w))
    image=rgb_luma(image)
    return image,z,mask,clipped


def render(meta,texture):
    left,z,mask,lclip=observation(meta,0,texture)
    right,_,_,rclip=observation(meta,1,texture)
    cam=meta["cam"]
    exact=cam["fx"]*cam["baseline_mm"]/z+cam["d_cx"]
    usable=(exact>=1/64)&(exact<96.)
    q=np.where(usable,np.rint(exact*64),0).astype("<u2")
    return left,right,q,exact,mask,lclip or rclip

def signature():
    files=[Path(__file__),Path(ctl.__file__),Path(ctl.__file__).with_name("dev_cache.py")]
    files+=sorted((ctl.ROOT/"verification/sim_python").glob("*.py"))+sorted(ctl.TRAIN.glob("*/annotations.json"))
    return {p.relative_to(ctl.ROOT).as_posix():sha(p) for p in files}


def wait_memory():
    gc.collect()
    start=time.monotonic()
    while psutil.virtual_memory().available<1800*1024**2:
        if time.monotonic()-start>2700:raise TimeoutError("PDS memory pressure")
        time.sleep(4)


def check():
    ps=list(poses())
    assert len(ps)==80 and len({p["sample"] for p in ps})==10
    # Deproject the centre ray into each camera. Check slab hit and
    # disparity with nonzero principal point offset and vertical residual.
    for p in ps:
        m=box(p)
        basis,center,half,b=m
        assert abs(np.linalg.det(basis)-1)<1e-12
        c=p["cam"]
        for eye in (0,1):
            ex=eye*c["baseline_mm"]
            xy=(center-[ex,0,0])[:2]/center[2]
            visible,d,k,co=trace(np.array([[xy[0]]]),np.array([[xy[1]]]),ex,m)
            points=np.array([ex,0.,0.])+np.r_[xy,1.]*d.item()
            assert visible.item() and np.max(abs(abs(basis@(points-center))-abs(np.array(co).ravel())))<1e-6
            assert abs(np.max(abs(basis@(points-center))/half)-1)<1e-5
            u=c["fx"]*points[0]/points[2]+c["cx"]
            right=c["fx"]*(points[0]-c["baseline_mm"])/points[2]+c["cx"]-c["d_cx"]
            assert abs(u-right-c["d_cx"]-c["fx"]*c["baseline_mm"]/d.item())<1e-9
    for i in (0,7,48,79):
        l,r,q,d,mask,clip=render(ps[i],TYPES[i%2])
        assert l.shape==q.shape==r.shape and mask.sum()>80 and not clip and np.max(abs(q/64-d))<.00782
    print("PASS 80 dual-eye poses, 160 centre-ray intersections, 4 rendered pairs")


def prepare(name):
    assert name.isalnum()
    psutil.Process().nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    folder=STORE/name
    folder.mkdir(parents=True)
    before=signature()
    meta=list(poses())
    save(folder/"design.json",dict(training=meta,looks=list(TYPES),sources=before))
    shutil.copyfile(__file__,folder/"placement_matrix.py")
    start=time.monotonic()
    rows=[]
    with (folder/"progress.jsonl").open("x") as f:
        for kind in TYPES:
            for i,p in enumerate(meta):
                wait_memory()
                l,r,q,exact,mask,clipped=render(p,kind)
                st=run_stereo_v6(l,r,dmax=96,frac=6,strict_mask=True,strict_c63=True,use_zncc=True)
                result=st["ref_q"]
                conf=st["ref_conf"]
                valid=(result>0)&(result!=65535)&mask
                coverage=float(valid.sum()/max(mask.sum(),1))
                mae=float(abs(result[valid]/64.-exact[valid]).mean()) if valid.any() else None
                data=folder/f"{kind}_{i:03d}.npz"
                # Keep ideal Q6 apart for the geometry-only diagnostic.
                with data.open("xb") as out:np.savez(out,left=l,right=r,q=result,conf=conf,ideal=q)
                row=dict(index=i,look=kind,filename=data.name,sha=sha(data),mae=mae,coverage=coverage,
                         visible=int(mask.sum()),clipped=clipped)
                rows.append(row)
                print(json.dumps(row,allow_nan=False),file=f,flush=True)
                if i%4==3:print(kind,i+1,round(time.monotonic()-start,1),flush=True)
                del st,result,conf,l,r,q,exact,mask,valid
    if before!=signature():raise RuntimeError("stimulus or matcher changed")
    save(folder/"complete.json",dict(n=len(rows),records=sha(folder/"progress.jsonl"),design=sha(folder/"design.json")))
    print("PASS",len(rows),"development observations")


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--prepare")
    a=ap.parse_args()
    if a.prepare:prepare(a.prepare)
    else:check()
