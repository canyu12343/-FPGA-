"""Challenge a smaller rectangle nested in a previously verified plane.

Only recent numeric vertices are used to *ask* whether the outer border is
still present. The evidence is entirely from both eyes and raw Q6 of the
current exposure. No stored image, voted length or propagated measurement.
"""
import numpy as np
from types import SimpleNamespace
from udp_contest_v9 import reliable
from .. import panels,measure
from ..field_lab.panel import scan


def contraction(reference,face):
    """One edge moves inward while three remain fixed in BOTH projections."""
    # The relevant footprint is in pixels. Only a corner displacement
    # of at least six pixels can witness a contraction.
    if all((a[0]-b[0])**2+(a[1]-b[1])**2<36. for a,b in zip(face["left"],reference["left"])):
        return None
    index=None
    for eye in ("left","right"):
        p=np.asarray(reference[eye])
        q=np.asarray(face[eye])
        diff=np.roll(p,-1,axis=0)-p
        length=np.linalg.norm(diff,axis=1)
        if length.min()<12.:return None
        normal=diff[:,[1,0]]*[-1.,1.]/length[:,None]
        side=np.sign(((p.mean(0)-p[0])*normal[0]).sum())
        d=(q-p)*side
        shift=(d*normal).sum(1)
        end=(np.roll(d,-1,axis=0)*normal).sum(1)
        i=np.argmax(shift+end)
        if min(shift[i],end[i])<6.:return None
        if max(np.delete(np.maximum(abs(shift),abs(end)),i))>4.5:return None
        if index is not None and i!=index:return None
        index=int(i)
    old=np.asarray(reference["corners"])
    new=np.asarray(face["corners"])
    n=panels.unit(np.cross(new[1]-new[0],new[3]-new[0]))
    # The candidate must be on the same physical plane. Allow a small
    # orientation change across a face but no switch to another depth.
    if np.max(abs((old-new.mean(0))@n))>max(4.,.015*new[:,2].mean()):return None
    return index


def witness(data,cam,reference,face,i):
    """24 bins spanning the surface between the two proposed edges.
    Count spatial support once per bin, outside the median footprint.
    """
    before=np.asarray(reference["corners"])
    now=np.asarray(face["corners"])
    a,b=before[[i,(i+1)%4]]
    c,d=now[[i,(i+1)%4]]
    u=np.linspace(.09,.91,24)[:,None]
    v=np.array([.3,.5,.7])[:,None]
    outer=(1.-u)*a+u*b
    inner=(1.-u)*c+u*d
    strip=outer[:,None,:]*(1.-v)+inner[:,None,:]*v
    x,y=np.rint(panels.project(strip,cam)).astype(int).transpose(2,0,1)
    q,conf=data[2:]
    h,w=q.shape
    if not ((x>=0)&(x<w)&(y>=0)&(y<h)).all():return None
    available=reliable(q[y,x],conf[y,x])
    n=panels.unit(np.cross(now[1]-now[0],now[3]-now[0]))
    rays=panels.rays(np.c_[x.ravel(),y.ravel()],cam)
    expected=cam["fx"]*cam["baseline_mm"]*(rays@n)/(now[0]@n)+cam["d_cx"]
    delta=q[y,x].astype(float)/64.-expected.reshape(x.shape)
    tol=max(.6,3.5*float(face["sigma_px"]))
    inlier=(abs(delta)<tol)&available
    outlier=(abs(delta)>=tol)&available
    # Geometric continuation is an independent veto even without an
    # outer intensity transition. An occluder is never a full rectangle.
    support=(inlier.sum(1)>outlier.sum(1))
    contrary=(outlier.sum(1)>inlier.sum(1))
    count=int(support.sum())
    reject=int(contrary.sum())
    sectors=int(support.reshape(4,6).any(1).sum())
    if reject>=8 and reject>count:return None
    optical=False
    try:
        length=np.linalg.norm(b-a)
        extent=length*.5
        origin=(a+b)*.5
        scale=origin[2]/cam["fx"]
        tangent=(b-a)/length
        outward=panels.unit((a-before[(i-1)%4]))
        patch=SimpleNamespace(center=origin,basis=np.stack((tangent,outward),1),scale=scale)
        _,angle,_,strength=scan(data,cam,patch,np.eye(2),[-extent/scale,-1.],[extent/scale,0.],1,1,3.)
        optical=abs(angle)<.095 and strength>.18
    except measure.NUMERIC:
        pass
    if (sectors>=3 and count>=10) or (optical and reject<4):
        return dict(edge=i,support=count,contrary=reject,sectors=sectors,optical=bool(optical))
    return None


def challenge(data,cam,reference,face):
    if reference is None or face is None:return None
    index=contraction(reference,face)
    return None if index is None else witness(data,cam,reference,face,index)
