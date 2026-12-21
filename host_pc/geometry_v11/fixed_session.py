"""Operator-controlled reference for a stationary parcel workbench.

An empty reference and optional first pose remain in this process's RAM for
at most three minutes between operations. Neither can drive the live stream.
An explicit operator assertion links the two poses of the same parcel.
"""
import threading,secrets,time
import numpy as np
import cv2
from udp_contest_v9 import reliable
from . import measure as m, stationary, capture_scope
from .panels import need


def observe(frames,geom):
    stationary.order(frames)
    images=[]
    for f in frames:
        geom.identity(f)
        need(not m.describe(f)["dim"],"dim")
        images.append((f["left"],f["right"]))
    # Reject motion and large exposure/light changes across the capture.
    x=np.asarray(images)
    change=abs(x[...,::3,::3].astype("i2")-x[0,...,::3,::3])
    need(max((change>20).mean(axis=(1,2,3)))<.035,"moved_surface")
    return x


def prepare(frames,geom):
    a=observe(frames,geom)
    bg=a.astype("f").mean(0)
    bg.flags.writeable=False
    for eye in bg:
        need(np.std(eye)>4 and np.mean(eye>=250)<.15,"weak_background")
    return tuple(bg)


def depth_proof(box,planes,cam):
    """Intersect trusted left rays with the fitted volume. No depth is filled."""
    q,c=planes[2:]
    pts=np.array(box["corners"],float)
    axes=pts[[1,2,4]]-pts[0]
    lengths=np.linalg.norm(axes,axis=1)
    u=axes/lengths[:,None]
    xyz=pts.mean(0)
    uv=np.array(box["left"])
    lo,hi=np.floor(uv.min(0)).astype(int),np.ceil(uv.max(0)).astype(int)
    yy,xx=np.mgrid[lo[1]:hi[1],lo[0]:hi[0]]
    rays=np.stack(((xx-cam["cx"])/cam["fx"],(yy-cam["cy"])/cam["fy"],np.ones_like(xx)),axis=-1)
    local=rays@u.T
    inside=xyz@u.T
    safe=np.where(np.abs(local)>1.e-9,local,1.e-9)
    near,far=(inside-.5*lengths)/safe,(inside+.5*lengths)/safe
    z=np.minimum(near,far).max(2)
    use=(z>0)&(z<np.maximum(near,far).min(2))
    # Exclude the outer Census footprint. Count support over image tiles
    # so one patch of lettering cannot certify the whole surface.
    core=cv2.erode(use.astype("u1"),np.ones((7,7),"u1"),borderValue=0)>0
    hit=core&reliable(q[yy,xx],c[yy,xx])
    need(hit.sum()>=24,"unconfirmed_planes")
    fb=cam["fx"]*cam["baseline_mm"]
    residual=q[yy[hit],xx[hit]]/64.-cam["d_cx"]-fb/z[hit]
    good=abs(residual)<1.
    tile=((xx[hit]-lo[0])*3//(hi[0]-lo[0]))+3*((yy[hit]-lo[1])*3//(hi[1]-lo[1]))
    blocks=np.unique(tile[good]).size
    need(good.mean()>.5 and blocks>=4,"depth_conflict")
    return dict(trusted=int(hit.sum()),agree=int(good.sum()),cells=int(blocks),
                median_px=float(np.median(abs(residual))))


def verify_box(model,data,cam):
    need(model["converged"],"did_not_converge")
    return depth_proof(model["box"],data,cam)


def view_difference(first,second):
    # Reference.box uses vertex bits 2 and 4 for its two horizontal edges.
    # Compare actual directions in camera space. A ninety degree turn of
    # a non-square base is useful. A mere relabelling of the axes is not.
    def floor(b):
        c=np.asarray(b["corners"],float)
        axes=c[[2,4]]-c[0]
        lengths=np.linalg.norm(axes,axis=1)
        need(min(lengths)>0 and np.isfinite(lengths).all(),"bad_pose")
        order=np.argsort(-lengths)
        return (axes/lengths[:,None])[order],max(lengths)/min(lengths)
    a,ra=floor(first)
    b,rb=floor(second)
    # Match the orientation equivalence already used in desk_pair.combine.
    cos=abs(a@b.T)
    best=float(cos[0,0] if min(ra,rb)>1.25 else cos.max())
    return float(np.degrees(np.arccos(np.clip(best,0.,1.))))


def verify_pair(previous,current,result,a,b,cam):
    angle=view_difference(previous["box"],current["box"])
    need(angle>10.,"angle_difference")
    result["depth_proof"]=verify_box(result,b,cam)
    result["previous_depth_proof"]=depth_proof(result["previous"],a,cam)
    # Both individual estimates and the shared fit must separate the poses.
    final=view_difference(result["previous"],result["box"])
    need(final>10.,"angle_difference")
    result["view_change_deg"]=final
    return result


def single(frames,geom,ref):
    # The empty table may be averaged. Depth never is: exactly one
    # original, verified exposure drives both the model and the cloud.
    from . import reference
    observe(frames,geom)
    f=frames[-1]
    geom.check(f)
    data=m.planes(f)
    model,bundle=reference.solve(data,m.camera(geom),ref)
    model["depth_proof"]=verify_box(model,data,m.camera(geom))
    return model,bundle


def combined(initial,second,cam):
    from . import reference
    def individual(bundle):
        _,rec,_,work=bundle
        return dict(box=reference.box(work["fit"],reference.unpack(rec["table"]),cam))
    first,last=map(individual,(initial,second))
    need(view_difference(first["box"],last["box"])>10.,"angle_difference")
    result=reference.pair(initial,second,cam,linked=True)
    return verify_pair(first,last,result,initial[0],second[0],cam)


class Bench:
    def __init__(self,owner):
        self.owner=owner
        self.lock=threading.Lock()
        self.clear()

    def clear(self):
        self.token=None
        self.expires=0.
        self.back=self.initial=None
        self.empty_id=self.pose_id=self.start_gen=None

    def expire(self):
        if self.lock.acquire(blocking=False):
            try:
                if self.token and time.perf_counter()>self.expires:self.clear()
            finally:self.lock.release()

    def take(self,mode,token):
        if not self.lock.acquire(blocking=False):return dict(ok=False,why="busy"),None
        try:
            return self.capture(mode,token)
        except m.NUMERIC as e:
            return dict(ok=False,why=str(e)[:90]),None
        finally:self.lock.release()

    def capture(self,mode,token):
        from . import dashboard as d
        p=self.owner
        t0=time.perf_counter()
        if mode=="empty":self.clear()
        else:
            need(self.token and secrets.compare_digest(self.token.encode(),token.encode()),"unknown_capture")
            if mode=="forget":
                self.clear()
                return dict(ok=True),None
            need(mode in ("parcel","recheck"),"unknown_view")
            if t0>=self.expires:
                self.clear()
                raise ValueError("expired")
            if mode=="recheck":need(self.initial is not None,"unknown_capture")
            else:self.initial=self.pose_id=None
        gen,frames,hz,counts=p.rx.read(t0)
        need(not p.rx.closed and len(frames)>=8 and t0-frames[-1]["seconds"]<.2,"missing_frames")
        f=frames[-1]
        seq=m.identity(f)
        if mode=="empty":
            bg=prepare(frames[-8:],p.geom)
        else:
            capture_scope.validate(self.empty_id,seq,self.start_gen,gen)
            if mode=="recheck":capture_scope.validate(self.pose_id,seq,self.start_gen,gen)
            model,bundle=single(frames[-8:],p.geom,self.back)
            if mode=="recheck":
                model=combined(self.initial,bundle,m.camera(p.geom))
        now=time.perf_counter()
        g,cur,_,_=p.latest()
        need(cur and g==gen and now-cur["seconds"]<.30 and now-f["seconds"]<10. and
             d.compatible(d.scene(f),d.scene(cur)),"moved_surface")
        if mode=="empty":
            self.back=bg
            self.start_gen=gen
            self.empty_id=seq
            self.token=secrets.token_hex(12)
            self.expires=now+180.
            return dict(ok=True,token=self.token,frame=f["frame_id"]),None
        need(now<self.expires,"expired")
        model.update(frame=seq,empty=self.empty_id,views=([self.pose_id,seq] if mode=="recheck" else [seq]),
                     single_frame=False,host_ms=1.e3*(now-f["seconds"]),ms=1.e3*(now-t0),
                     key=d.tag(f),age_ms=1.e3*(now-f["seconds"]))
        meta=d.info(p.geom,f,hz,p.hz,counts,now)
        meta.update(ok=True,live=True,available=True,source="rigid",shots=dict(rigid=model),
                    errors={},done={},active={})
        d.encode(meta)
        if mode=="parcel":
            self.initial,self.pose_id=bundle,seq
        else:self.clear()
        return meta,f["raw"]
