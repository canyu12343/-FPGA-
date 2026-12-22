"""Measure the actual support under the parcel from surrounding exposed rays.

Use the visible lid and support sample in a common metric chart. A local
floor fit is restricted to a ring outside both silhouettes. The opposite
regime (two vertical faces) relies on observed inverse depth gradients.
"""
from dataclasses import dataclass
import numpy as np
import cv2
from ..panels import need,rays
from .. import measure
from ..optics import projective as pg
from ..joint import lines
from . import face_planes


@dataclass(frozen=True)
class Contact:
    origin: np.ndarray
    n: np.ndarray
    predicted: float
    lid: float
    samples: int
    sectors: int
    scatter: float
    original: float


def region(chart,pose,code,stable):
    """Surround the projected footprint and reject the shadow of the object
    in both camera frames. The rig and the object need not be centred."""
    vertices=pose.points()
    pair=lines.projection(vertices,chart.cam)
    extent=np.ptp(pair[0],axis=0)
    radius=np.clip(np.sqrt(np.prod(extent))*.65,44.,128.)
    h,w=code.shape
    def distance(uv):
        mask=np.ones((h,w),np.uint8)
        hull=cv2.convexHull(np.rint(uv*16).astype(np.int32))
        cv2.fillConvexPoly(mask,hull,0,shift=4)
        return cv2.distanceTransform(mask,cv2.DIST_L2,5)
    left=distance(pair[0])
    right=distance(pair[1])
    ok=stable&(left>10.)&(left<radius)
    y,x=np.nonzero(ok)
    d=code[y,x].astype(float)/64.-chart.cam["d_cx"]
    uv=np.column_stack((x,y))
    base=rays(uv,chart.cam)
    expected=-(base@chart.n)*(chart.F*chart.B/chart.h)
    px=np.rint(x-d-chart.cam["d_cx"]).astype(int)
    near=np.abs(d-expected)<np.clip(.026*expected,.18,.66)
    keep=(d>1.)&(expected>1.)&near&(px>=1)&(px<w-1)&(right[y,np.clip(px,0,w-1)]>9.)
    pix=uv[keep]
    world=base[keep]*(chart.F*chart.B/d[keep,None])
    need(len(pix)>140,"sparse_surround")
    return pix,world


def ground(chart,pose,pix,world):
    foot=pose.points()[::2].mean(0)
    tx,ty=chart.u,chart.t
    scale=np.linalg.norm(pose.side[1:])
    u,v,h=((world-foot)@np.stack((tx,ty,chart.n)).T).T
    # Limit the influence of unrelated background with similar disparity.
    local=(abs(u)<1.6*scale)&(abs(v)<1.6*scale)
    block=pix[:,0]//10+64*(pix[:,1]//10)
    chosen=np.flatnonzero(local)
    need(len(chosen)>=90,"no_ground_ring")
    chosen=chosen[np.lexsort((h[chosen],block[chosen]))]
    _,first,count=np.unique(block[chosen],return_index=True,return_counts=True)
    idx=chosen[(first+count//2)[count>=4]]
    need(len(idx)>=16,"too_few_tiles")
    data=np.column_stack([u[idx]/scale,v[idx]/scale,np.ones(len(idx))])
    z=h[idx]
    need(np.ptp(data[:,0])>.45 and np.ptp(data[:,1])>.25,"one_strip")
    labels=(np.floor((np.arctan2(v[idx],u[idx])+np.pi)*(4./np.pi))).astype(int)%8
    sector_n=np.bincount(labels,minlength=8)
    sectors=int(np.sum(sector_n>=2))
    need(sectors>=3,"one_sided_ground")
    weight=1./np.maximum(sector_n[labels],4.)
    x=np.array([0.,0.,np.median(z)])
    for _ in range(7):
        e=data@x-z
        sigma=max(.25,1.4826*float(np.median(abs(e-np.median(e)))))
        w=weight/np.hypot(1.,e/sigma)
        m=(data.T*w)@data
        need(np.isfinite(m).all() and np.linalg.cond(m)<180.,"unstable_contact")
        # Use measured global gravity when a tilt is not observable.
        m[:2,:2]+=np.eye(2)*(sigma/(.01*scale))**2
        x=np.linalg.solve(m,data.T@(w*z))
    n=chart.n-tx*x[0]/scale-ty*x[1]/scale
    n/=np.linalg.norm(n)
    need(float(chart.n@n)>.999,"tilted_surround")
    return foot+x[2]*chart.n,n,len(idx),sectors,sigma


def inspect(sys,pose,q,valid):
    need(sys.data.index[0]==1 and sys.data.counts[0]>=6,"insufficient_lid")
    chart=sys.chart
    center=pose.points()[::2].mean(0)
    samples=region(chart,pose,q,valid)
    origin,n,num,sectors,noise=ground(chart,pose,*samples)
    pick=sys.axis==0
    measured=sys.data.ray[pick,:3]*(chart.F*chart.B/sys.data.code[pick,None])
    level=(measured-origin)@n
    gap=float(np.dot(center-origin,n))
    original=float(np.dot(center,chart.n)+chart.h)
    return Contact(origin,n,gap,float(np.median(level)),num,sectors,noise,original)


def refit(sys,old,contact,source):
    pose=pg.Pose.read(old["corners"],sys.chart.cam)
    x=contact
    drop=pose.axes[0]@x.n
    need(drop>.995,"not_vertical")
    if source=="support":
        extra=x.predicted/drop
    elif source=="lid":
        extra=x.lid/drop-pose.side[0]
    elif source=="balance":
        extra=.5*((x.lid+x.predicted)/drop-pose.side[0])
    else:raise ValueError("estimator")
    need(abs(extra)<pose.side[0]*.08,"ground_conflict")
    # Keep the supported roof fixed. The opposite plane moves by the physical
    # contact disagreement. No scaling of horizontal measurements or depth.
    v=pose.points()
    v[::2]-=pose.axes[0]*extra
    side=pose.side.copy()
    side[0]+=extra
    shift=np.linalg.norm(lines.projection(v,sys.chart.cam)-sys.before,axis=2)
    err=np.median(abs(sys.data.error(v,sys.chart.cam)))
    need(np.max(shift)<=5. and err<=.28,"different_image")
    m=measure.geometry(side[[1,2,0]],v,sys.chart.cam)
    return dict(m,method=old["method"],height_adjustment_mm=float(extra),
                contact=dict(original=x.original,gap=x.predicted,lid=x.lid,
                             tiles=x.samples,sectors=x.sectors,scatter=x.scatter))


def wall_pair(sys):
    need(sys.method=="facets" and min(sys.data.counts[1:])>=5,"few_wall_samples")
    out=face_planes.solve(sys,free=True)
    n0=sys.chart.n
    p=pg.Pose.read(out["corners"],sys.chart.cam)
    need(p.axes[0]@n0>.99,"tilt")
    return out
