"""Developer-only box geometry stress tests. No held/test/real/blind folders.
OBJ train dimensions set the shape in the renderer; inference receives only
rectified stereo images, focal geometry, Q6 disparity and (optional) confidence.
"""
import argparse,json,os,site,sys,time,hashlib
from pathlib import Path
for k in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS","NUMBA_NUM_THREADS"):
    os.environ[k]="1"
import numpy as np
sys.path.append(site.getusersitepackages())
import cv2
cv2.setNumThreads(1)
ROOT=Path(__file__).resolve().parents[2]
TRAIN=ROOT/"datasets_external/CubeRefine-R-CNN/data/train"
OUT=ROOT/"verification/board_test_kit/results_v9"
sys.path[:0]=[str(ROOT/"software/host_pc"),str(ROOT/"verification/sim_python"),str(ROOT/"verification/v7_verify/geometry")]
import parcel
from metrology_v7 import measure_box_v7
from metrology_v6 import measure_box_v6
from plane_model_v7 import rays_for


def shapes():
    paths=sorted(TRAIN.glob("*/annotations.json"))
    assert len(paths)==10
    for i,path in enumerate(paths):
        if TRAIN.resolve() not in path.resolve().parents:raise ValueError("not a train sample")
        src=json.loads(path.read_text(encoding="utf8"))["annotations"][0]
        d=src["pose"]["dimensions"]
        dims=np.array([*sorted([d["length"],d["width"]],reverse=True),d["height"]])
        yield path.parent.name,dims*150/max(dims),float((17+31*i)%90)


def render(dims,z,pitch,yaw,size="720",appearance="plain",variant="exact",shot=0):
    height,width,fx=(720,1280,1172.) if size=="720" else (480,640,586.)
    B=30.4
    cx,cy=width*.5,height*.5
    K=(fx,cx,cy)
    cam=dict(fx=fx,fy=fx,cx=cx,cy=cy,baseline_mm=B,d_cx=0.)
    a,t=np.deg2rad([pitch,yaw])
    n=np.array([0.,-np.cos(a),-np.sin(a)])
    d=np.array([1.,0.,0.])
    e=np.cross(n,d)
    frame=np.column_stack((np.cos(t)*d+np.sin(t)*e,-np.sin(t)*d+np.cos(t)*e,n))
    center=np.array([0.,0.,z])
    b=-n@center+dims[2]*.5
    if b<=dims[2]:raise ValueError("camera below object")
    verts=np.array([[x,y,h] for h in (-.5,.5) for y in (-.5,.5) for x in (-.5,.5)])
    quads=[[0,1,3,2],[4,5,7,6],[0,2,6,4],[1,3,7,5],[0,1,5,4],[2,3,7,6]]
    faces=np.array([[q[0],q[1],q[2]] for q in quads]+[[q[0],q[2],q[3]] for q in quads])
    P=(verts*dims)@frame.T+center
    rays=rays_for((height,width),fx,fx,cx,cy)
    desk=-(rays@n)/b
    stereo=[]
    for eye in (0,1):
        points=P-[eye*B,0.,0.]
        inv,gray=parcel.render(points,faces,K,(height,width))
        # Integrate the silhouette at 4x. Surface depth always samples pixel
        # centres. No rendered mask or exact pose is handed to the estimator.
        uv=points[:,:2]/points[:,2:]*fx+[cx,cy]
        poly=cv2.convexHull(np.round(uv*4+1.5).astype("i"))
        ss=np.zeros((4*height,4*width),np.uint8)
        cv2.fillConvexPoly(ss,poly,255)
        alpha=cv2.resize(ss,(width,height),interpolation=cv2.INTER_AREA).astype('f')/255
        if appearance=="plain":
            scene=50.+alpha*155.
        elif appearance=="paper":
            # Aperiodic, band-limited 3-D texture at fixed physical scale.
            # The desk and paper are rendered at separate ray intersections.
            rng=np.random.default_rng(88371)
            tile=rng.normal(size=(1024,1024)).astype("f")
            def field(inv,scale):
                depth=np.divide(1.,inv,out=np.zeros_like(inv),where=inv>0)
                u=(rays[:,:,0]*depth+eye*B+.13*depth)/scale
                v=(rays[:,:,1]*depth-.41*depth)/scale
                return cv2.remap(tile,u.astype("f"),v.astype("f"),cv2.INTER_CUBIC,
                                 borderMode=cv2.BORDER_WRAP)
            bg=100.+31*field(desk,5.)+16*field(desk,13.)
            obj=175.+15*field(inv,5.)+9*field(inv,17.)
            scene=bg+alpha*(obj-bg)
        elif appearance=="texture":
            # Repeatable planar texture. Warped with the same 3-D hit coordinates in each eye.
            depth=np.divide(1.,np.maximum(inv,desk),out=np.zeros_like(inv),where=np.maximum(inv,desk)>0)
            X=rays[:,:,0]*depth+eye*B
            Y=rays[:,:,1]*depth
            obj=135.+47*np.sin(.48*X+.27*Y)+45*np.cos(.33*X-.61*Y)
            bg=82.+35*np.cos(.15*X-.35*Y)+38*np.sin(.37*X+.21*Y)
            scene=bg+alpha*(obj-bg)
        else:raise ValueError(appearance)
        if appearance=="paper":
            scene=scene*(1.+.03*eye)+np.random.default_rng(306+eye+2*shot).normal(0.,1.5,scene.shape)
        stereo.append(np.clip(np.rint(cv2.GaussianBlur(scene.astype("f"),(5,5),.65)),0,255).astype("uint8"))
        if eye==0:
            valid=inv>0
            disp=fx*B*np.maximum(inv,desk)
    if variant=="observation":return tuple(stereo)
    if variant=="exact":
        q=np.rint(disp*64)
        q=np.where((q>=1)&(q<96*64),q,0).astype("uint16")
        conf=None
    elif variant=="matcher":
        from stereo_v6_golden import run_stereo_v6
        match=run_stereo_v6(*stereo,dmax=96,frac=6,strict_mask=True,strict_c63=True,use_zncc=True)
        q,conf=match["ref_q"],match["ref_conf"]
    else:raise ValueError(variant)
    keep=valid&(q!=65535)&(q>0)
    audit=dict(visible=int(valid.sum()),fraction=float(keep.sum()/max(1,valid.sum())),
               mae=float(np.abs(q[keep]/64-disp[keep]).mean()) if keep.any() else None)
    return (*stereo,q,dict(**cam,conf_u8=conf)),audit


def run(args):
    directory=OUT/("control_"+args.name)
    directory.mkdir()
    algos={"joint_H":lambda l,r,q,**kw:measure_box_v6(l,r,q,mode="joint_H",z_min_mm=120,z_max_mm=4500,**kw),
           "v7":measure_box_v7}
    if "v9" in args.methods:
        from observed_cuboid_v9 import measure
        algos["v9"]=measure
    files=[Path(__file__),Path(parcel.__file__)]
    files+=[ROOT/"software/host_pc"/p for p in ("metrology_v7.py","metrology_v6.py","metrology_v5.py",
             "plane_model_v7.py","surface_geometry_v7.py","silhouette_v71.py","cuboid_solver_v7.py","workstation_3d.py")]
    if "v9" in args.methods:files.append(ROOT/"software/host_pc/observed_cuboid_v9.py")
    files+=[p for p in (ROOT/"verification/sim_python").glob("*.py")]
    files+=sorted(TRAIN.glob("*/annotations.json"))
    def manifest():
        return {p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    freeze=manifest()
    (directory/"manifest.json").write_text(json.dumps(dict(options=vars(args),hashes=freeze),indent=2))
    t=time.time()
    limits={500:1.,1000:1.5,2000:2.,3000:3.}
    counts={}
    with (directory/"scenes.jsonl").open("x",encoding="utf8") as f:
        for scene,dims,yaw in shapes():
            for pitch in args.pitch:
                for z in args.z:
                    data,audit=render(dims,z,pitch,yaw,args.size,args.appearance,args.variant)
                    for name in args.methods:
                        result=dict(scene=scene,pitch=pitch,z=z,yaw=yaw,truth=dims.tolist(),method=name,
                                    pass_all=False,**audit)
                        try:
                            pred=algos[name](*data[:3],**data[3])
                            if pred.get("valid"):
                                vals=np.array([pred[k] for k in ("L_mm","W_mm","H_mm")])
                                ratios=vals/dims
                                error=100*(np.r_[ratios,np.prod(ratios)]-1)
                                result.update(err=error.tolist(),pred=vals.tolist(),pass_all=bool(np.all(abs(error)<limits[z])),
                                              fit=bool(pred.get("fit",{}).get("accepted")),route=pred.get("route","legacy"))
                            else:result["reason"]=pred.get("reject_reason","invalid")
                        except Exception as exc:
                            import traceback
                            traceback.print_exc()
                            result["reason"]="exception:"+type(exc).__name__
                        k=f"{name}/{pitch}/{z}"
                        v=counts.setdefault(k,[0,0,0])
                        v[0]+=int(result["pass_all"]);v[1]+=int("err" in result);v[2]+=1
                        print(json.dumps(result,allow_nan=False),file=f,flush=True)
            print(scene[:8],round(time.time()-t,1),flush=True)
    if manifest()!=freeze:raise ValueError("source changed during test")
    (directory/"summary.json").write_text(json.dumps(counts,indent=2))
    print(counts)


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("name")
    ap.add_argument("--size",choices=["720","480"],default="720")
    ap.add_argument("--pitch",nargs="+",type=float,default=[23.5,65.0])
    ap.add_argument("--z",nargs="+",type=int,default=[500,1000,2000,3000])
    ap.add_argument("--methods",nargs="+",choices=["joint_H","v7","v9"],default=["joint_H","v7"])
    ap.add_argument("--variant",choices=["exact","matcher"],default="exact")
    ap.add_argument("--appearance",choices=["plain","texture"],default="plain")
    a=ap.parse_args()
    if not a.name.replace("_","").isalnum():ap.error("run name")
    run(a)

