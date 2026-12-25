"""Geometric two-face support and silhouette alignment, diagnostic units only.
Inputs are trusted Q6 samples and two edge maps. No box priors or depth filling.
"""
import numpy as np
from . import box_face_v10 as base

F=base.F_NOMINAL
def coords(pts):
    return np.column_stack((pts[:,0]-320.,pts[:,1]-240.,np.full(len(pts),F)))/pts[:,2:]
def frame(V,k,n):
    P=V[k];delta=V[(k+1)%4]-P
    w=float(np.linalg.norm(delta))
    e=delta/w
    return P,e,np.cross(n,e),w
def bounded_mode(s,pad):
    if not len(s):return None
    a=np.sort(s)
    count=np.searchsorted(a,a+pad,side='right')-np.searchsorted(a,a-pad,side='left')
    b=a[np.argmax(count)]
    for _ in range(2):
        subset=s[np.abs(s-b)<1.45*pad]
        if not len(subset):return None
        b=np.median(subset)
    return float(b)

def hinge(points,Q,fit,k):
    V,n=fit['V'],fit['n']
    P,e,m,w=frame(V,k,n)
    # Visibility from both camera centres. A left-only sliver is ambiguous.
    a=float(P@m)
    b=float((P-[1.,0,0])@m)
    z=P[2]
    if min(a,b)<.02*z:return None
    d=np.median(fit['T'][:,2])
    if not 0<d<96:return None
    sigma=max(.08,1.48*fit['res'])
    sigma_s=max(a,b)*sigma/d
    sigma_n=abs(float(P@n))*sigma/d
    tol=max(2.7/d,1.95*sigma_s)
    floor=max(2.05*sigma_n,3/d)
    local=Q-P
    u=local@e;s=local@m;t=local@n
    across=np.linalg.norm(V[(k+3)%4]-P)
    candidate=(u>0)&(u<w)&(t>floor)&(t<1.55*max(w,across))&(s>-.22*across)&(s<.31*across)
    if candidate.sum()<13:return None
    typical=bounded_mode(s[candidate],tol)
    if typical is None:return None
    hit=candidate&(abs(s-typical)<tol+.025*t)
    if hit.sum()<13 or np.ptp(u[hit])<.52*w:return None
    depth=float(np.percentile(t[hit],95))
    if depth<max(floor*1.55,.03*across):return None
    bins=np.floor(np.array([u[hit]/w,np.clip((t[hit]-floor)/(depth-floor),0,.999)])*np.array([[6],[3]])).astype(int)
    if np.unique(bins[0]).size<5 or np.unique(bins[0]+6*bins[1]).size<7:return None
    # Exclude duplicates behind this surface and a parallel unrelated object.
    wall=abs(t)<max(.065,1.55*sigma_n)
    on=wall&(u>0)&(u<w)
    face=on&(s-typical<.27*across)&(s-typical>0)
    if face.sum()<12:return None
    if (on&(s<typical-2.6*tol)).sum()>max(5,.045*face.sum()):return None
    return dict(offset=typical,sigma=sigma_s,extent=depth,span=w,support=int(hit.sum()))
def move_rect(V,moves):
    A=(V[1]-V[0])/np.linalg.norm(V[1]-V[0])
    B=(V[3]-V[0])/np.linalg.norm(V[3]-V[0])
    t,r,b,l=moves
    return V+np.array([l*A+t*B,-r*A+t*B,-r*A-b*B,l*A-b*B])
def shifted(fit,pts,segments):
    Q=coords(pts)
    V=fit["V"]
    hints=[hinge(pts,Q,fit,k) for k in range(4)]
    if not any(hints):return fit,hints
    moves=[h["offset"] if h else 0. for h in hints]
    U=move_rect(V,moves)
    dims=np.linalg.norm(U[[1,3]]-U[0],axis=1)
    if np.any(dims<=.01):return fit,[None]*4
    out=dict(fit,V=U,dims=dims)
    return out,hints

def split_planes(pts,fit,segments):
    """Recover an unresolved crease using only binocular lines and FPGA depth.
    Any second plane must explain held-out spatial tiles and meet its neighbour
    at the candidate seam. A printed line on a flat face is not a second plane.
    """
    V=fit['V']
    poly=base.image_uv(V)
    area=abs(float(np.linalg.det(np.stack((poly[1]-poly[0],poly[3]-poly[0])))))
    left,right=segments
    if min(len(left),len(right))==0 or area<500:return None
    L=np.linalg.norm(left[:,0]-left[:,1],axis=1)
    cen=left.mean(1)
    take=np.flatnonzero((L>.48*np.sqrt(area))&((cen>poly.min(0))&(cen<poly.max(0))).all(1))
    if len(take)==0:return None
    x,y,d=pts.T
    scope=((pts[:,:2]>poly.min(0)-2)&(pts[:,:2]<poly.max(0)+2)).all(1)
    est=np.median(fit['T'][:,2])
    scope&=(abs(d-est)<.36*est)
    scores=[]
    check=((x.astype(int)//12+2*(y.astype(int)//12))%4)==0
    for j in take[np.argsort(-L[take])[:7]]:
        O,B=left[j]
        a=(B-O)/L[j]
        normal2=np.array([-a[1],a[0]])
        offset=(pts[:,:2]-O)@normal2
        s=(pts[:,:2]-O)@a
        sel=scope&(s>-.04*L[j])&(s<1.04*L[j])
        use=[sel&(sign*offset>1.5) for sign in (1,-1)]
        if min(m.sum() for m in use)<max(.145*sel.sum(),45):continue
        planes=[base.plane_fit(x,y,d,m&~check) for m in use]
        if any(p is None for p in planes):continue
        n0,n1=[base.normal(p) for p in planes]
        if abs(n0@n1)>.38:continue
        edge=left[j]
        d0,d1=[edge@p[:2]+p[2] for p in planes]
        if (np.max(abs(d0-d1))>max(.72,.014*est) or
            (planes[0][:2]-planes[1][:2])@normal2>=0):continue
        ep=edge.astype(float).copy()
        ep[:,0]-=(d0+d1)/2
        match=np.linalg.norm(right[:,0]-right[:,1],axis=1)>.36*L[j]
        e=right[match]
        if len(e)==0:continue
        v=ep[1]-ep[0];v/=np.linalg.norm(v)
        b=np.array([-v[1],v[0]])
        block=(e-ep[0])@v
        span=np.minimum(block.max(1),L[j])-np.maximum(block.min(1),0)
        if not np.any((span>.35*L[j])&(np.max(abs((e-ep[0])@b),axis=1)<3.5)):continue
        acc=[];score=0;quality=[]
        for keep,p in zip(use,planes):
            held=keep&check
            if held.sum()<9:break
            new=abs(x*p[0]+y*p[1]+p[2]-d)
            old=abs(x*fit['p'][0]+y*fit['p'][1]+fit['p'][2]-d)
            if np.mean(new[held]<.68)<.64:break
            diff=np.mean(np.minimum(old[held],1.8))-np.mean(np.minimum(new[held],1.8))
            if diff<-.085:break
            score+=diff
            acc.append(keep&(new<np.maximum(.68,.017*d)))
            quality.append(diff)
        if len(acc)!=2 or score<.30:continue
        for p,keep in zip(planes,acc):
            scores.append((float(keep.sum()*score),dict(mask=keep,p=p)))
    return max(scores,key=lambda x:x[0])[1] if scores else None

