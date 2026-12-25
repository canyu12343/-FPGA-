"""Operator-selected trihedral junction in one calibrated left view.

Four *pixels* address one physical junction and the other ends of its
two horizontal arms and upright, in that order. Depth and metric scale
come solely from current native samples. No dimensions, identity, range
band, sensor tilt or annotations may enter this API.
"""
import numpy as np
import cv2
from .. import panels
from ..panels import need
from ..joint import lines


def clicks(xy):
    p = np.asarray(xy,float)
    need(p.shape==(4,2) and np.isfinite(p).all() and
         (p>=0.).all() and (p<=[639.,479.]).all(),"guide_pixels")
    length = np.linalg.norm(p[:,None]-p[None],axis=2)
    need(np.min(length+np.eye(4)*1000.)>=8.,"guide_short")
    need(abs(p[0,1]-p[3,1])>14. and abs(p[0,0]-p[3,0])<.7*
         abs(p[0,1]-p[3,1])+4.,"guide_vertical")
    d = p[[1,2,3]]-p[0]
    z = d/np.linalg.norm(d,axis=1,keepdims=True)
    need(abs(z[2]@z[:2].T).max()<.995 and z[0]@z[1]<.97,"guide_arms")
    top = int(d[2,1]>0.)
    return p,np.array([top,2+top,4+top,1-top])


def projection(v,cam,eye):
    return (v[...,:2]-[eye*cam["baseline_mm"],0.])/v[...,2:]*[cam["fx"],cam["fy"]]+[
          cam["cx"]-eye*cam["d_cx"],cam["cy"]]


def visible(xyz,cam):
    """Which axes support a face in both eyes? Preserve vertices for projection."""
    axes = xyz[:,lines.BITS]-xyz[:,0,None]
    size = np.linalg.norm(axes,axis=2)
    observers = np.array([[0.,0.,0.],[cam["baseline_mm"],0.,0.]])
    d = np.einsum("nkd,nid->nki",axes/size[:,:,None],observers-xyz[:,0,None])
    near,far = d.max(2)<0., d.min(2)>size
    faces = np.where(far,lines.BITS,0)
    both = near|far
    return faces,both


def trials(c,points,ids):
    """Condition on yaw. Project each arm length analytically along its ray."""
    cam=c.cam
    ray=panels.rays(points,cam)
    a0,a=ray[0],ray[1:]
    angle=np.deg2rad(np.arange(-89.5,90.,1.))
    h=np.sin(angle)[:,None]
    k=np.cos(angle)[:,None]
    arms=np.stack((k*c.u+h*c.t,-h*c.u+k*c.t,np.broadcast_to(c.n,(len(h),3))),axis=1)
    M=(arms[:,:,:2]-arms[:,:,2:]*a[:,:2])*[c.F,cam["fy"]]
    denom=np.sum(M**2,axis=2)
    d=np.sum(M*(points[1:]-points[0]),axis=2)/np.maximum(.01,denom)
    use=(np.min(denom,axis=1)>(.085*c.F)**2)&(np.min(abs(d),axis=1)>.008)
    use&=((d[:,2]<0)==bool(ids[0]))
    # The point at unit optical depth is arbitrary. First obtain a depth
    # proposal from independently measured empty floor surrounding the box.
    delta=arms[use]*d[use,:,None]
    base=a0+delta[:,2]*ids[0]
    sides=delta[:,[2,0,1]].copy()
    sides[:,0]*=1-2*ids[0]
    unit=base[:,None]+lines.COEFFICIENTS@sides
    z=-(base@c.n)
    mask=(z>.01)&(unit[:,:,2].min(1)>.33)&(unit[:,:,2].max(1)<3.)
    peak=c.F*c.B*z[mask]/c.h
    unit=unit[mask]
    use=(peak>1.)&(peak<108.)
    unit,peak=unit[use],peak[use]
    need(len(peak),"guide_floor_crossing")
    xyz=unit*((c.F*c.B)/peak)[:,None,None]
    face,seen=visible(xyz,cam)
    # Every selected arm must be incident to at least one visible surface.
    # Two faces passing through the junction suffice for all three arms.
    incident=seen&(face==(ids[0]&lines.BITS))
    keep=(incident.sum(1)>=2)
    pair=np.stack([projection(xyz,cam,j) for j in (0,1)])
    err=np.linalg.norm(pair[0][:,ids]-points,axis=2)
    keep&=(err.max(1)<12.)&(err.mean(1)<5.)
    keep&=((pair>=0.)&(pair<[640.,480.])).all((0,2,3))
    need(keep.any(),"guide_alignment")
    return unit[keep],peak[keep],face[keep],seen[keep],err[keep]


def mesh():
    along=np.linspace(.155,.845,7)
    u,v=np.meshgrid(along,along)
    return np.c_[1.-u.ravel()-v.ravel(),u.ravel(),v.ravel()]


def sample_surface(unit,face,visible,cam,observed):
    """Native returns on a uniform interior grid. No invented depth at misses."""
    q,ok=observed
    batch=np.arange(len(face))[:,None,None]
    offsets=np.array([[0,2,4],[0,1,4],[0,1,2]])
    sides=unit[batch,face[...,None]+offsets]
    pts=mesh()@sides
    image=projection(pts,cam,0)
    x,y=np.rint(image).astype(int).transpose(3,0,1,2)
    inside=(x>=0)&(y>=0)&(x<640)&(y<480)&visible[:,:,None]
    x,y=x.clip(0,639),y.clip(0,479)
    d=q[y,x]/64.-cam["d_cx"]
    good=inside&ok[y,x]&(d>.8)
    return pts[...,2],d,good


def estimate(c,unit,peak,face,seen,ev):
    z,d,good=sample_surface(unit,face,seen,c.cam,ev.observed)
    values=d*z
    # The common reciprocal depth has the same value on every plane
    # after backprojection. A narrow side cannot inherit the long wall.
    width=.235+.003*np.abs(d)
    guess=peak.copy()
    for _ in range(5):
        scaled=(guess[:,None,None]-values)/z/width
        wt=good/(1.+scaled**2)
        prior=.32+.011*peak
        reg=((.235+.003*peak)/prior)**2
        guess=(np.sum(wt*values,axis=(1,2))+reg*peak)/(wt.sum((1,2))+reg)
    mass=wt.sum(2)
    value=np.sqrt(mass/(good.sum(2)+8.))
    two=np.sort(value,axis=1)[:,-2:]
    diversity=.65*two[:,0]+.35*two[:,1]
    use=(np.sum(mass>1.7,axis=1)>=2)&(abs(guess-peak)<1.+.05*peak)
    need(use.any(),"guide_two_planes")
    return use,guess,diversity


def edge_merit(eyes,cam,xyz,face,seen):
    edges=lines.TRANSITIONS
    # Outer edges have one exposed adjacent plane. Interior creases have two.
    ab=edges[:,0]^edges[:,1]
    adjacent=((edges[:,0,None]&lines.BITS)==face[:,None])&seen[:,None]
    visible=np.sum(adjacent&(ab[:,None]!=lines.BITS),axis=2)
    pair=np.stack([projection(xyz,cam,j) for j in (0,1)])
    a=pair[:,:,edges[:,0]]
    dif=pair[:,:,edges[:,1]]-a
    norm=np.linalg.norm(dif,axis=3)
    normal=dif[...,[1,0]]*[-1.,1.]/np.maximum(.01,norm[...,None])
    center=a[:,:,:,None]+np.linspace(.105,.895,26)[:,None]*dif[:,:,:,None]
    shifts=np.arange(-6.,6.1,1.)
    def response(img,p,n):
        xy=p[...,None,:]+n[:,:,None,None,:]*shifts[:,None]
        coords=xy.reshape(-1,len(shifts)*26,2).astype("f")
        val=cv2.remap(img,coords,None,cv2.INTER_LINEAR).reshape(xy.shape[:-1]).astype(float)
        v=val[...,3:]-val[...,:-3]
        return v/(16.+abs(v))
    left,right=(response(img,p,n) for img,p,n in zip(eyes,center,normal,strict=True))
    aligned=np.sqrt(np.maximum(0.,left*right))*np.sign(left)
    change=.64*abs(aligned.mean(2))+.36*abs(aligned).mean(2)
    merit=(change*np.exp(-.5*((shifts[1:-2]+.5)/2.65)**2)).max(2)
    weights=np.where(visible==1,1.,np.where(visible==2,.6,0.))*(norm.min(0)>8.)
    return (merit*weights).sum(1)/np.maximum(1.,weights.sum(1))


def choose(c,ev,points,ids):
    unit,peak,face,seen,err=trials(c,points,ids)
    use,p,raw=estimate(c,unit,peak,face,seen,ev)
    xyz=unit[use]*(c.F*c.B/p[use])[:,None,None]
    merit=edge_merit(ev.eyes,c.cam,xyz,face[use],seen[use])
    fit=np.exp(-.5*np.mean((err[use]/2.9)**2,axis=1))
    contact=np.exp(-.5*((p[use]-peak[use])/(.24+.01*peak[use]))**2)
    total=(.19+merit)*(.16+raw[use])*(.2+.8*fit)*(.62+.38*contact)
    best=total.argmax()
    need(merit[best]>.085,"guide_optics")
    return xyz[best],dict(candidates=len(xyz),edges=float(merit[best]),stereo=float(raw[use][best]),
         foot_px=float(peak[use][best]),hinge_px=float(p[use][best]),
         start_mm=lines.basis(xyz[best])[1].tolist())


def suggest(v,cam,place="best"):
    """Suggest an editable junction from an existing numerical model only."""
    visibility=lines.facing(v,cam)
    uv=lines.projection(v,cam)[0]
    options=[]
    for j in range(8):
        if place=="lower" and j&1:continue
        if place=="upper" and not (j&1):continue
        ids=np.r_[j,j^2,j^4,j^1]
        side=visibility[((j&lines.BITS)>0).astype(int),np.arange(3)]
        if side.sum()<2:continue
        clicks=uv[ids]
        b=clicks[1:]-clicks[0]
        length=np.linalg.norm(b,axis=1)
        strength=np.linalg.svd(b,compute_uv=False)[-1]
        priority=(int(side.sum()),float(length.min()+strength*.24))
        options.append((priority,clicks))
    if not options:raise ValueError("no_corner")
    return max(options,key=lambda x:x[0])[1]
