"""Local motion veto for registered OSC9 static bursts.

The global camera checks in temporal_v7 remain in force. The test below
examines the region of a proposed cuboid in both original rectified sequences.
It can only withhold a result. It never warps, interpolates or generates depth.
"""
from workstation_depth_v9 import np,cv2
from plane_model_v7 import mad
from contest_measure_v9 import measure as measured
import time,math
MAX=.35
MODE="binocular_similarity_v1"
FAIL=(ValueError,FloatingPointError,OverflowError,cv2.error,np.linalg.LinAlgError)
OUTPUT={"quality","corners_xyz_mm","corners_px","xyz_mm","range_mm","image_center",
        "volume_cm3","dimensions_mm"}
KEYS=("fx","fy","cx","cy","baseline_mm","d_cx")


def project(corners,cam,eye):
    v=np.array(corners,dtype="d",copy=True)
    if eye not in (0,1) or v.shape!=(8,3) or not np.isfinite(v).all() or v[:,2].min()<=0:
        raise ValueError("burst_model")
    fx,fy,cx,cy,B,dc=[cam[k] for k in KEYS]
    v[:,0]-=eye*B
    return v[:,:2]/v[:,2:]*[fx,fy]+[cx-eye*dc,cy]


def gradients(crop):
    blur=cv2.GaussianBlur(crop.astype("f"),(5,5),.82)
    dx=cv2.Scharr(blur,cv2.CV_32F,1,0,scale=1./32.)
    dy=cv2.Scharr(blur,cv2.CV_32F,0,1,scale=1./32.)
    return blur,dx,dy


def local_eye(images,uv):
    if len(images)!=8 or uv.shape!=(8,2) or not np.isfinite(uv).all():raise ValueError("burst_projection")
    h,w=images[0].shape
    if any(img.shape!=(h,w) or img.dtype!="u1" for img in images):raise ValueError("burst_images")
    if np.any(uv<3.) or np.any(uv>np.array([w-4,h-4])):raise ValueError("clipped_motion_zone")
    x,y,W,H=cv2.boundingRect(uv.astype("f"))
    x0=max(0,x-6);y0=max(0,y-6)
    sl=np.s_[y0:y+H+6,x0:x+W+6]
    polygon=uv-[x0,y0]
    mask=np.zeros(images[0][sl].shape,"u1")
    pt=cv2.convexHull(np.rint(16.*polygon).astype("i"))
    cv2.fillConvexPoly(mask,pt,1,shift=4)
    if mask.sum()<48:raise ValueError("tiny_motion_zone")
    distance=cv2.distanceTransform(1-mask,cv2.DIST_L2,5)
    iy,ix=np.nonzero(distance<1.6)
    # Keep both boundary and interior texture in a bounded regression.
    if len(ix)>8200:
        take=np.linspace(0,len(ix)-1,8200,dtype=int)
        ix=ix[take];iy=iy[take]
    def sample(im):return tuple(v[iy,ix].astype(float) for v in gradients(im[sl]))
    center=polygon.mean(0)
    radius=float(np.max(np.linalg.norm(polygon-center,axis=1)))
    if radius<3.:raise ValueError("motion_baseline")
    u,v=(ix-center[0])/radius,(iy-center[1])/radius
    ref,lx,ly=sample(images[0])
    if ref.std()<3.:raise ValueError("no_local_texture")
    cells=ix//5+(mask.shape[1]//5+1)*(iy//5)
    track=[[0.,0.,0.,0.]]
    err=[0.]
    for current in images[1:]:
        im,rx,ry=sample(current)
        g=(rx+lx)*.5
        k=(ry+ly)*.5
        # Brightness offset and gain are independent of the four motion terms.
        shade=(im+ref)*.5
        design=np.column_stack((g,k,g*u+k*v,-g*v+k*u,np.ones(len(u)),(shade-shade.mean())/max(1.,shade.std())))
        d=ref-im
        beta=np.zeros(6)
        for step in range(4):
            residual=d-design@beta
            noise=max(.5,float(mad(residual)))
            w0=1./(1.+(residual/(3.*noise))**2)
            gram=design.T@(w0[:,None]*design)
            if np.linalg.cond(gram)>1.e6:raise ValueError("local_motion_unobservable")
            inv=np.linalg.inv(gram)
            beta=inv@(design.T@(w0*d))
        residual=d-design@beta
        scores=np.array([np.bincount(cells,weights=x) for x in (design.T*(w0*residual))])
        robust=inv@scores
        cov=(noise**2*inv+robust@robust.T)[:4,:4]
        if not np.isfinite(beta).all() or not np.isfinite(cov).all():raise ValueError("invalid_motion")
        # Conditional local uncertainty, no calibrated error probability implied.
        err.append(float(np.sqrt(max(0.,np.trace(cov)))))
        track.append(beta[:4].tolist())
    return dict(moves=track,scatter=err,sites=len(ix),radius_px=radius)


def spans(trace,uv):
    m=np.asarray(trace["moves"],dtype=float)
    e=np.asarray(trace["scatter"],dtype=float)
    r=float(trace["radius_px"])
    uv=np.asarray(uv,dtype=float)
    if not (m.shape==(8,4) and e.shape==(8,) and uv.shape==(8,2) and
            all(np.isfinite(z).all() for z in (m,e,uv)) and np.all(m[0]==0.) and
            e[0]==0. and np.min(e)>=0. and 48<=trace["sites"]<=8200 and
            math.isfinite(r) and r>=3.):raise ValueError("invalid_motion_trace")
    rel=uv-uv.mean(0)
    if not math.isclose(float(np.max(np.linalg.norm(rel,axis=1))),r,abs_tol=1.e-6):
        raise ValueError("wrong_motion_zone")
    u,v=(rel/r).T
    dx=m[:,0:1]+m[:,2:3]*u-m[:,3:4]*v
    dy=m[:,1:2]+m[:,2:3]*v+m[:,3:4]*u
    dist=np.hypot(dx[:,None]-dx,dy[:,None]-dy)
    return float(dist.max()),float(e.max())


def validate(record,xyz,cam):
    if record["method"]!=MODE or record["max_px"]!=MAX or len(record["eyes"])!=2:
        raise ValueError("unknown_motion_policy")
    bounds=[]
    for eye,trace in enumerate(record["eyes"]):
        uv=project(xyz,cam,eye)
        if (trace.get("eye")!=("left","right")[eye] or np.shape(trace.get("anchor"))!=(2,) or
                not np.allclose(trace["anchor"],uv.mean(0),rtol=0.,atol=1.e-6)):
            raise ValueError("wrong_motion_eye")
        bounds.append(spans(trace,uv))
    if max(b[0] for b in bounds)>MAX:raise ValueError("object_motion")
    if 2.*max(b[1] for b in bounds)>MAX:raise ValueError("object_motion_uncertain")
    return bounds


def observe(frames,xyz,cam):
    if len(frames)!=8:raise ValueError("burst_length")
    eyes=[]
    for e,k in enumerate(("left","right")):
        uv=project(xyz,cam,e)
        result=local_eye([f[k] for f in frames],uv)
        eyes.append(dict(result,eye=k,anchor=uv.mean(0).tolist()))
    return dict(method=MODE,max_px=MAX,eyes=eyes)


def screen(result,frames,cam):
    if result["n"]!=8 or "dimensions_mm" not in result:return result
    try:
        record=observe(frames,result["corners_xyz_mm"],cam)
        validate(record,result["corners_xyz_mm"],cam)
        return dict(result,object_motion=record)
    except FAIL as exc:
        withheld={k:v for k,v in result.items() if k not in OUTPUT}
        return dict(withheld,reason=str(exc) if isinstance(exc,ValueError) else "object_motion_failure")


def measure(frames,lock,*,numeric="cached"):
    """The live entry point, only after both global and local acceptance."""
    t=time.perf_counter()
    r=measured(frames,lock,numeric=numeric)
    if r["n"]==1:return r
    tested=screen(r,frames,lock.cam)
    if "object_motion" in tested:
        from contest_record_v9 import sample_id
        keys=[sample_id(f) for f in frames]
        if [tuple(k) for k in r["frame_keys"]]!=keys:raise ValueError("changed_motion_input")
        tested["object_motion"]["frame_keys"]=keys
    lock.check()
    return dict(tested,solver_ms=(time.perf_counter()-t)*1000.)


def check_receipt(record,cam,*,required=False):
    witness=record.get("object_motion")
    if "dimensions_mm" not in record or record["n"]!=8:
        if "object_motion" in record:raise ValueError("unexpected_motion_witness")
        return
    if not required and "object_motion" not in record:return
    try:
        if (not isinstance(witness,dict) or [tuple(k) for k in witness["frame_keys"]]!=
                [tuple(k) for k in record["frame_keys"]] or len(witness["frame_keys"])!=8):
            raise ValueError("wrong_motion_frames")
        motion=record["motion"]
        if not (len(motion)==2 and 0.<=motion[0]<=MAX and 0.<=motion[1]<=6.):
            raise ValueError("invalid_global_motion")
        validate(witness,record["corners_xyz_mm"],cam)
    except (TypeError,IndexError,KeyError,AttributeError,OverflowError) as exc:
        raise ValueError("missing_motion_witness") from exc

