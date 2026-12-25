"""Join sparse markings only on an independently supported physical plane.

High confidence on a label alone can bias both a rectangle and its normal.
Two ink regions can be separated by a featureless part of the same face.
Opposing depth evidence in the gap, including a different wall between two
cards at the same range, must block that join.
"""
import cv2
import numpy as np
from .. import panels as p, measure
from ..panels import need


def barrier(data,plane,one,two):
    """A corridor through two observed regions. Unknown depth has no vote."""
    q,c=data[2:]
    from_,to_=(np.median(z[:,:2],axis=0) for z in (one,two))
    direction=to_-from_
    length=np.linalg.norm(direction)
    if length<1.:return False
    perp=direction[::-1]*np.array([-1.,1.])/length
    spread=min(np.percentile(abs((z[:,:2]-mid)@perp),75)
               for z,mid in ((one,from_),(two,to_)))
    half=float(np.clip(spread,4.,22.))
    steps=np.linspace(0.,1.,max(3,int(length*.75)))
    path=from_+steps[:,None]*direction
    offsets=np.linspace(-half,half,15)
    pts=path[:,None,:]+offsets[:,None]*perp
    x,y=np.rint(pts).astype(int).transpose(2,0,1)
    if np.min(x)<0 or np.max(x)>=640 or np.min(y)<0 or np.max(y)>=480:
        return True
    z=q[y,x]/64.
    use=((c[y,x]&210)==194)&(z>=2.)&(z<96.)
    pred=plane[0]*x+plane[1]*y+plane[2]
    off=use&(abs(z-pred)>np.clip(.045*pred,.6,1.25))
    block=off.sum(1)>.5*len(offsets)
    return bool(np.any(block[1:]&block[:-1]))


def shared(data,cam,cloud,lab,accepted,primary,plane,offset,n,components):
    """Return a subset of the observed samples. Nothing fills the gaps."""
    inside=accepted&(lab==primary)
    root=cloud[inside]
    sizes=np.bincount(lab[accepted],minlength=len(components))
    origin=np.median(root[:,:2],axis=0)
    length=np.maximum(12.,np.ptp(root[:,:2],axis=0))
    use=inside.copy()
    for which in np.argsort(-sizes)[:9]:
        if not which or which==primary or sizes[which]<32:continue
        bits=accepted&(lab==which)
        ext=cloud[bits]
        span=np.ptp(ext[:,:2],axis=0)
        if span.min()<12.:continue
        center=np.median(ext[:,:2],axis=0)
        if np.linalg.norm((center-origin)/np.maximum(length,span))>4.:continue
        try:
            direction,distance,sigma=p.pencil(ext,cam)
        except measure.NUMERIC:continue
        if (sigma>.25 or np.linalg.norm(direction-n)>.16 or abs(distance/offset-1.)>.08):
            continue
        # A small noisy patch cannot dictate the depth along a distant ray.
        # A larger patch must also predict the depth back at the original seed.
        pred=cam["fx"]*cam["baseline_mm"]/distance*(
            p.rays(root[::max(1,len(root)//256),:2],cam)@direction)+cam["d_cx"]
        err=abs(pred-root[::max(1,len(root)//256),2])
        if np.median(err)>.53 or barrier(data,plane,root,ext):continue
        use|=bits
    return use


def supported(data,cam,formula,rough):
    """A robust 2-D footprint, at one third resolution for acquisition only."""
    q,c=data[2:]
    part=np.s_[1::3,1::3]
    raw,code=q[part],c[part]
    v,u=np.nonzero(((code&210)==194)&(raw>=128)&(raw<6144))
    cloud=np.column_stack([3*u+1,3*v+1,raw[v,u]/64.])
    x,y,d=cloud.T
    n,offset,sigma=rough.normal,rough.distance,rough.error
    lo,hi=np.percentile(rough.samples[:,:2],[3.,97.],axis=0)
    core=(x>=lo[0])&(x<=hi[0])&(y>=lo[1])&(y<=hi[1])
    for _ in range(2):
        a,b,k=formula(cam,n,offset)
        accepted=abs(d-(a*x+b*y+k))<np.clip(3.25*sigma,.29,.59)
        mask=np.zeros_like(raw,"u1")
        mask[v[accepted],u[accepted]]=1
        grown=cv2.dilate(mask,np.ones((5,5),"u1"))
        body=cv2.morphologyEx(grown,cv2.MORPH_OPEN,np.ones((9,9),"u1"))
        _,labels,components,_=cv2.connectedComponentsWithStats(body)
        lab=labels[v,u]
        accepted&=lab>0
        votes=np.bincount(lab[accepted&core],minlength=1)
        need(votes.max()>=10,"insufficient_ink")
        selected=shared(data,cam,cloud,lab,accepted,int(votes.argmax()),(a,b,k),offset,n,components)
        samples=cloud[selected]
        need(len(samples)>=48,"too_sparse")
        n,offset,sigma=p.pencil(samples,cam)
        need(sigma<.30 and np.linalg.norm(n-rough.normal)<.17 and
             abs(n[1])<.60 and n[2]>.35,"unresolved_region")
    return n,offset,sigma,samples
