"""Foreground point samples for inspection when a metric cuboid is not available.

No neural or inferred depth. The output is a subset of the original, trusted
camera raster. Local filters can discard but cannot edit a vertex. These
samples are not evidence that a complete box or a particular face exists.
"""
from workstation_depth_v9 import cv2,np
from udp_contest_v9 import reliable
from contest_geometry_v9 import camera_ok
from surface_consensus_v9 import valid_proof
from contest_record_v9 import sample_id

VERSION="OSC9-foreground-1"
DT=np.dtype([("xyz","<f4",(3,)),("gray","u1"),("q","<u2"),("conf","u1"),("u","<u2"),("v","<u2")])
NMIN=32


def require(x,tag):
    if not x:raise ValueError(tag)


def photo(left,right,x,y,d):
    """Stereo correlation around each measured match. A rejected point stays absent."""
    # Compare over one fixed displacement per patch. Weighting a point more
    # heavily cannot turn a hole or an inpainted pixel into an observation.
    v,u=np.indices((5,5),dtype="f").reshape(2,-1)-2.
    out=np.zeros(len(x),bool)
    for i in range(0,len(x),4096):
        sl=slice(i,i+4096)
        X=x[sl,None].astype("f")+u
        Y=y[sl,None].astype("f")+v
        R=X-d[sl,None].astype("f")
        ok=(X[:,0]>=0)&(Y[:,0]>=0)&(R[:,0]>=0)&(X[:,-1]<left.shape[1])&(
           R[:,-1]<=left.shape[1]-1)&(Y[:,-1]<left.shape[0])
        a=cv2.remap(left,X,Y,cv2.INTER_NEAREST).astype("f")
        b=cv2.remap(right,R,Y,cv2.INTER_LINEAR).astype("f")
        a-=a.mean(axis=1,keepdims=True)
        b-=b.mean(axis=1,keepdims=True)
        sx=(a*a).sum(1)
        sy=(b*b).sum(1)
        # Constrain a local contrast above digitization noise in each eye.
        out[sl]=ok&(np.minimum(sx,sy)>=25.*3.**2)&((a*b).sum(1)>.70*np.sqrt(sx*sy))
    return out


def masks(left,right,q,c,cam,loc):
    """Return ROI masks for nested development comparisons."""
    camera_ok(cam)
    require(loc.get("found") and loc.get("kind")=="visible_surface" and valid_proof(loc),"not_located")
    require(q.ndim==2 and q.shape==c.shape==left.shape==right.shape and
            q.dtype=="<u2" and left.dtype==right.dtype==c.dtype=="u1","bad_raster")
    h,w=q.shape
    a,b,X,Y=loc["box"]
    require(all(isinstance(t,(int,np.integer)) for t in (a,b,X,Y)) and
            0<=a<X<w and 0<=b<Y<h and a-.5<=loc["u"]<=X+.5 and b-.5<=loc["v"]<=Y+.5,
            "invalid_surface_bounds")
    p=np.asarray(loc["plane_disp"],float)
    sigma=loc["sigma"]
    fx,fy,cx,cy,B,dc=(cam[k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    fb=fx*B
    scale=np.linalg.norm(p)
    require(p.shape==(3,) and scale>0 and abs(scale*loc["plane_d"]-fb)<1.e-5 and
            np.allclose(-p/scale,loc["n"],atol=1.e-7) and 0.<sigma and np.isfinite(sigma),
            "inconsistent_table")
    z0=float(loc["xyz_mm"][2])
    require(np.isfinite(z0) and z0>0,"invalid_center")
    sl=np.s_[b:Y+1,a:X+1]
    code=q[sl]
    d=code.astype(float)/64.-dc
    raw=reliable(code,c[sl])&(d>fb/12000.)&(d<fb/120.)
    y,x=np.ogrid[b:Y+1,a:X+1]
    desk=(x-cx)*(p[0]/fx)+(y-cy)*(p[1]/fy)+p[2]
    # Physical depth interval determined by the observed region, not by class.
    margin=np.hypot((X-a+1)/fx,(Y-b+1)/fy)
    axial=abs(fb-z0*d)<=z0*(d*margin+3.*sigma)
    above=raw&axial&(d-desk>3.*sigma)
    # A connected foreground may contain several visible sides. Require
    # three other supported neighbors without changing their disparities.
    core=above&(cv2.boxFilter(above.astype("u1"),cv2.CV_16U,(3,3),normalize=False,
                              borderType=cv2.BORDER_CONSTANT)>=4)
    if core.any():
        n,cc,stats,_=cv2.connectedComponentsWithStats(core.astype("u1"),connectivity=8)
        keep=stats[:,cv2.CC_STAT_AREA]>=max(9,0.01*stats[1:,cv2.CC_STAT_AREA].max())
        keep[0]=False
        core=keep[cc]
    m=np.zeros_like(raw)
    yy,xx=np.nonzero(core)
    if len(xx):
        m[yy,xx]=photo(left,right,xx+a,yy+b,code[yy,xx].astype(float)/64.)
    return sl,dict(rectangle=raw,elevated=above,spatial=core,confirmed=m)


def vertices(left,q,c,cam,region,mask):
    """Keep pixel identity and raw values, with the original calibrated XYZ."""
    y,x=np.nonzero(mask)
    x+=region[1].start
    y+=region[0].start
    out=np.empty(len(x),DT)
    out["u"],out["v"],out["gray"],out["q"],out["conf"]=x,y,left[y,x],q[y,x],c[y,x]
    require(np.all(reliable(out["q"],out["conf"])),"untrusted_samples")
    d=q[y,x].astype(float)/64.-cam["d_cx"]
    z=cam["fx"]*cam["baseline_mm"]/d
    out["xyz"][:,0]=(x-cam["cx"])*z/cam["fx"]
    out["xyz"][:,1]=(y-cam["cy"])*z/cam["fy"]
    out["xyz"][:,2]=z
    require(np.isfinite(out["xyz"]).all() and np.all(z>0.),"invalid_position")
    return out


def samples(frame,loc,cam):
    require(frame is not None and loc is not None and frame["calib_id"] and frame["frac"]==6 and
            (frame["height"],frame["width"])==frame["disp_q"].shape and
            sample_id(frame)==tuple(loc.get("frame_key",())),"surface_frame_identity")
    l,r,q,c=[frame[t] for t in ("left","right","disp_q","conf")]
    region,a=masks(l,r,q,c,cam,loc)
    v=vertices(l,q,c,cam,region,a["confirmed"])
    require(len(v)>=NMIN,"insufficient_foreground")
    counts={k:int(y.sum()) for k,y in a.items()}
    return v,counts


def ply(v):
    require(v.dtype==DT and v.ndim==1 and len(v)>=NMIN,"missing_points")
    h=("ply\nformat binary_little_endian 1.0\n"
       "comment Rectified left camera mm. Visible Q6 foreground candidates only.\n"
       "comment Unmeshed observations. No inferred box, volume or hidden surfaces.\n"
       f"element vertex {len(v)}\nproperty float x\nproperty float y\nproperty float z\n"
       "property uchar intensity\nproperty ushort disparity_q6\nproperty uchar confidence\n"
       "property ushort pixel_u\nproperty ushort pixel_v\nend_header\n")
    return h.encode("ascii")+v.tobytes()

