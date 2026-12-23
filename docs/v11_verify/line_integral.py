"""View-specific line integrals and a common two-view rigid pose.

Project a candidate prism into both eyes. For each visible finite edge,
integrate the oriented gradient along possible tilted lines in a narrow
strip. Do not interpolate a missing disparity or fit an unconstrained 2D
cuboid. A retained observation is a measured line, with independent
endpoint displacements in each eye. It constrains a single physical prism.
"""
from dataclasses import dataclass
from functools import lru_cache
import cv2
import numpy as np

from geometry_v11 import measure
from geometry_v11.joint import lines,bundle
from geometry_v11.optics import projective as pg
from geometry_v11.panels import need

NS=41
FRACTION=np.linspace(.085,.915,NS)
ST=.375


@dataclass
class Segment:
    ids: np.ndarray
    estimates: np.ndarray
    merit: np.ndarray
    seen: np.ndarray
    size: np.ndarray
    valid: np.ndarray
    silhouette: np.ndarray


@lru_cache(6)
def table(n):
    # Endpoints in pixels at the actual projected vertices, not at an
    # arbitrary position along the *metric* edge.
    p=ST*np.arange(-n,n+1)
    da,db=np.meshgrid(p,p,indexing="ij")
    offset=da.ravel()[:,None]*(1.-FRACTION)+db.ravel()[:,None]*FRACTION
    prior=np.exp(-.5*((da+db)**2/(2.*.83*n*ST)**2+(da-db)**2/(1.45*n*ST)**2))
    return np.ascontiguousarray((offset/ST+n).astype('f')),prior.ravel()


def velocity(signal,n):
    """Sub-grid maximum of the 2D line integral; reject boundary optima."""
    x,prior=table(n)
    count=len(signal)
    grid=np.tile(x,(count,1))
    high=np.arange(signal.shape[0]*NS,dtype="f").reshape(-1,1,NS)
    rows=np.broadcast_to(high,(count,len(x),NS)).reshape(grid.shape)
    need(grid.shape[0]<32767,"too_many_line_trials")
    data=signal.reshape(count*NS,signal.shape[2])
    a=cv2.remap(data,grid,rows,cv2.INTER_LINEAR).reshape(count,len(x),NS)
    # An isolated letter cannot carry the ends of a full edge. Keep a
    # sign-invariant term for genuine changes of contrast along the object.
    strength=abs(a)
    side=(np.minimum(strength[:,:,:13].mean(2),strength[:,:,-13:].mean(2)))
    score=.46*abs(a.mean(2))+.32*strength.mean(2)+.22*side
    weighted=score*prior
    # The prior selects the basin only. Let the measured line choose its
    # subpixel location without penalizing the slope a second time.
    m=n*2+1
    start=weighted.argmax(1)
    rr,cc=np.divmod(start,m)
    r,c=np.divmod(np.arange(m*m),m)
    near=(abs(rr[:,None]-r)<=2)&(abs(cc[:,None]-c)<=2)
    at=np.argmax(score*near,axis=1)
    i,j=np.divmod(at,m)
    inside=(i>0)&(i<m-1)&(j>0)&(j<m-1)
    batch=np.arange(count)
    def q(dx,dy):
        return score[batch,np.clip(at+dx*m+dy,0,m*m-1)]
    u,v,s,t=q(1,0),q(-1,0),q(0,1),q(0,-1)
    h,k=2*q(0,0)-u-v,2*q(0,0)-s-t
    cross=(q(1,-1)+q(-1,1)-q(1,1)-q(-1,-1))*.25
    det=h*k-cross**2
    along=(u-v)*.5
    across=(s-t)*.5
    di=(k*along-cross*across)/np.maximum(1.e-12,det)
    dj=(h*across-cross*along)/np.maximum(1.e-12,det)
    best=ST*np.c_[i-n+di,j-n+dj]
    merit=score[batch,at]
    seen=(strength[batch,at]>.15).mean(1)
    ok=inside&(det>1.e-9)&(abs(di)<1.05)&(abs(dj)<1.05)&(merit>.155)&(seen>.41)
    return best,merit,seen,ok


def integrals(eyes,points,cam,n=11):
    """Use the physical silhouette once when two nearby ridges merge."""
    pairs=np.array(lines.visible(points,cam),int)
    ids=pairs[:,:2]
    uv=lines.projection(points,cam)
    pos=uv[:,ids]
    tangent=pos[:,:,1]-pos[:,:,0]
    size=np.linalg.norm(tangent,axis=2)
    normal=tangent[:,:,[1,0]]*[-1.,1.]/np.maximum(.01,size[:,:,None])
    origin=pos[:,:,0,None]+tangent[:,:,None]*FRACTION[:,None]
    keep=size>8.
    for i,(a,b) in enumerate(ids):
        if pairs[i,2]:continue
        for j,(c,d) in enumerate(ids):
            if i==j or a^b!=c^d:continue
            gap=origin[:,i]-pos[:,j,0,None]
            t=(gap*tangent[:,j,None]).sum(2)/np.maximum(size[:,j,None]**2,.01)
            delta=abs((gap*normal[:,j,None]).sum(2))
            conflict=((t>=0.)&(t<=1.)&(delta<3.5))
            keep[:,i]&=conflict.mean(1)<.25
    x=(np.arange(-n-6,n+7)*ST)[:,None]
    xy=origin[:,:,:,None,:]+normal[:,:,None,None,:]*x
    raw=np.stack([lines.sample(image,k) for image,k in zip(eyes,xy,strict=True)])
    core=raw[...,9:-3]-raw[...,3:-9]
    wide=raw[...,12:]-raw[...,:-12]
    # One signed, bounded measurement per position. Saturation rescales
    # a whole stroke; it must not move the peak toward the narrowest ink.
    limit=np.maximum(abs(wide).max(axis=-1,keepdims=True),15.)
    strength=core/(9.+.68*limit)
    valid=((xy[...,0]>=1.)&(xy[...,0]<=638.)&(xy[...,1]>=1.)&(xy[...,1]<=478.))
    strength*=valid[...,3:-9]&valid[...,9:-3]
    energy=strength.astype("f").reshape(-1,NS,2*n+1)
    best,merit,seen,ok=velocity(energy,n)
    best=best.reshape(2,len(ids),2)
    obs=pos+best[:,:,:,None]*normal[:,:,None,:]
    good=keep&ok.reshape(keep.shape)
    return Segment(ids,obs,merit.reshape(keep.shape),seen.reshape(keep.shape),size,
                   good,pairs[:,2].astype(bool))


def anchors(segment):
    keep=segment.valid.all(0)
    need(keep.sum()>=4,"few_paired_lines")
    ids=segment.ids[keep]
    length=segment.size[:,keep].min(0)
    # The noise floor accounts for finite resolution and adjacent strokes.
    # Avoid claiming arbitrarily small errors from a few hundred samples.
    weight=segment.merit[:,keep].min(0)
    exposure=np.clip(segment.seen[:,keep].min(0),.1,1.)
    sigma=np.hypot(.18,.35/np.sqrt(np.minimum(14.,length/9.)*exposure*weight))
    repeated=np.repeat(ids,2,axis=0)
    targets=segment.estimates[:,keep].reshape(2,-1,2)
    return lines.Lines(repeated,targets,np.repeat(sigma,2),weight,
                       segment.silhouette[keep],exposure)


def equations(c,pose,strokes,interior,shift,origin,*,ground=True):
    xyz,jac,axes=pose.differential()
    uv,uv_j=pg.optical(c.cam,xyz,jac)
    uv[1,:,1]+=shift
    uv_j=np.concatenate([uv_j,np.zeros(uv_j.shape[:-1]+(1,))],axis=3)
    uv_j[1,:,1,9]=1.
    e,j=pg.strokes(strokes,uv,uv_j)
    terms=[(e.ravel(),j.reshape(-1,10),1./np.tile(strokes.spread,2),.68)]
    e,j=pg.native(pose,interior,xyz,jac,axes)
    def append(e,j,weight,width):
        terms.append((e,np.column_stack([j,np.zeros(len(e))]),weight,width))
    append(e,j,interior.inverse_sigma,.19)
    if ground:
        e,j=pg.ground(c,pose,xyz,jac,axes)
        append(e,j,np.ones(4),1.7)
    # Changes of the vertical epipolar residual are nuisance variables.
    # The original projected hull is weak evidence, just to bound drift.
    terms.append((np.r_[(uv-origin).ravel(),shift],np.vstack([uv_j.reshape(-1,10),np.eye(10)[9]]),
                  np.r_[np.full(32,1./5.),1./.45],4.))
    err,mat,inv,width=zip(*terms)
    err=np.hstack(err)
    width=np.repeat(width,[len(t[0]) for t in terms])
    weight=np.concatenate(inv)**2/np.hypot(1.,err/width)
    J=np.vstack(mat)
    return err,J,weight


def adjust(c,ev,initial,loops=3):
    seed=pg.Pose.read(initial["corners"],c.cam)
    origin=lines.projection(seed.points(),c.cam)
    shift=0.
    pose=seed
    stats={}
    for n in (12,9,7)[:loops]:
        xyz=pose.points()
        seg=integrals(ev.eyes,xyz,c.cam,n)
        strokes=anchors(seg)
        interior=bundle.quantized_observations(c.cam,xyz,*ev.observed)
        for _ in range(5):
            err,J,weight=equations(c,pose,strokes,interior,shift,origin)
            A=J.T*weight
            delta=np.linalg.solve(A@J+np.eye(10)*1.e-4,-A@err)
            pose=pose.step(delta[:9])
            shift+=float(delta[-1])
            if np.linalg.norm(delta)<.001:break
        motion=np.linalg.norm(lines.projection(pose.points(),c.cam)-origin,axis=2)
        need(abs(shift)<=1.2 and motion.max()<8. and
             np.max(abs(np.log(pose.side/seed.side)))<.22,"line_drift")
        stats=dict(lines=len(strokes.edges)//2,peak=float(motion.max()),vertical=shift,
                   counts=list(interior.counts),
                   native=float(np.median(abs(interior.error(pose.points(),c.cam)))),
                   ids=strokes.edges[::2].tolist(),weights=strokes.strength.tolist())
    box=measure.geometry(pose.side[[1,2,0]],pose.points(),c.cam)
    return dict(box,method=initial["method"]),stats
