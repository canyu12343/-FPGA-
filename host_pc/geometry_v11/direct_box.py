"""Direct measurement in two views of a rectangular solid on a stationary table.

An earlier observation supplies an initial pose and the local support plane.
All six free parameters (translation in the plane, yaw, height and two
base spans) are refit from the current exposure. There is no dimension
prior in the observations or in the final information matrix.
"""
import numpy as np
import cv2
from scipy.special import ndtr
from . import measure as m
from .panels import need
from udp_contest_v9 import reliable

BITS=np.array([1,2,4])
CODE=((np.arange(8)[:,None]&BITS)>0).astype(float)
CODE[:,1:]-=.5
EDGES=np.array(m.EDGES)
AXES=(EDGES[:,0]^EDGES[:,1])[:,None]==BITS
SIGNS=np.where((EDGES[:,0,None]&BITS)!=0,1.,-1.)
RAY=np.arange(-6,7,dtype=float)
SHIFT=np.arange(-8,9,dtype=float)*.5
TEMPLATE=ndtr(RAY[None,:]-SHIFT[:,None])
TEMPLATE-=TEMPLATE.mean(1,keepdims=True)
NORM=np.linalg.norm(TEMPLATE,axis=1)
TEMPLATE/=NORM[:,None]
T=np.linspace(.08,.92,21)
SQUARE=np.stack(np.meshgrid(np.arange(1,14)/14.,np.arange(1,14)/14.),2).reshape(-1,2)
FACE_IDS=np.asarray([[0,b,b|c,c] for b,c in ((2,4),(4,1),(1,2))])
I=np.eye(6)


class Frame:
    def __init__(self,box,cam):
        pts=np.asarray(box["corners"],float)
        m.geometry(box["dims"],pts,cam,sensor=(1280,720))
        vectors=pts[BITS]-pts[0]
        self.dims=np.linalg.norm(vectors,axis=1)
        self.base=vectors/self.dims[:,None]
        if self.base[0,1]>0:self.base[0]*=-1.
        self.foot=pts.mean(axis=0)-self.base[0]*self.dims[0]/2.
        self.arm=max(self.dims[1:])
        self.camera=cam
        self.f=np.array([cam["fx"],cam["fy"]])
        self.mid=np.array([cam["cx"],cam["cy"]])
        self.mm=self.foot[2]/self.f[0]
        self.origins=np.array([[0.,0.,0.],[cam["baseline_mm"],0.,0.]])
        need(min(self.dims)>2.5 and self.mm>0,"invalid_seed")

    def project(self,p):
        rot=p[2]/self.arm
        c,s=np.cos(rot),np.sin(rot)
        B=np.array([[1.,0.,0.],[0.,c,s],[0.,-s,c]])@self.base
        dims=self.dims+p[3:]
        need(np.min(dims)>2.5,"negative_span")
        foot=self.foot+p[:2]@self.base[1:]
        local=CODE*dims
        points=foot+local@B
        need(np.min(points[:,2])>0,"behind")
        # World derivative, with yaw scaled to the longest base axis.
        J=np.empty((8,3,6))
        J[:,:,:2]=self.base[1:].T
        J[:,:,2]=(local[:,1:2]*B[2]-local[:,2:3]*B[1])/self.arm
        J[:,:,3:]=CODE[:,None,:]*B.T
        relative=points[None,:,:]-self.origins[:,None,:]
        norm=relative[:,:,:2]/relative[:,:,2:]
        uv=norm*self.f+self.mid
        uv[1,:,0]-=self.camera["d_cx"]
        d=(J[None,:,:2,:]-norm[:,:,:,None]*J[None,:,2:3,:])*(self.f/relative[:,:,2:])[:,:,:,None]
        center=points.mean(0)
        axis=(self.origins-center)@B.T
        sides=np.where(abs(axis)>.5*dims,np.sign(axis),0.)
        return dict(points=points,J=J,B=B,dims=dims,uv=uv,d=d,center=center,sides=sides)


def gradient(eyes,X):
    """Normal displacement from step correlation with independent luma per sample."""
    uv,j=X["uv"],X["d"]
    near=(X["sides"][:,None,:]==SIGNS)&~AXES
    vis=near.sum(2)
    pair=uv[:,EDGES]
    vec=pair[:,:,1]-pair[:,:,0]
    length=np.linalg.norm(vec,axis=2)
    active=(vis>0)&(length>=7.)
    need(active.sum(1).min()>=5,"no_second_surface")
    normals=vec[:,:,::-1]*np.array([1.,-1.])/np.maximum(1.,length[:,:,None])
    # Scale near-corner weights independently from radiance.
    pos=pair[:,:,0,None,:]+T[:,None]*vec[:,:,None,:]
    grid=(pos[:,:,:,None,:]+normals[:,:,None,None,:]*RAY[:,None]).astype("f")
    coords=grid.reshape(2,-1,len(RAY),2)
    luma=np.stack([cv2.remap(a,b,None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
           for a,b in zip(eyes,coords)]).reshape(2,12,len(T),-1).astype(float)
    luma-=luma.mean(-1,keepdims=True)
    mode=np.einsum("...k,jk->...j",luma,TEMPLATE)
    score=mode**2
    best=np.argmax(score,axis=3)
    index=best.ravel()
    r=np.arange(len(index))
    a=score.reshape(len(index),-1)
    maximum=a[r,index].reshape(best.shape)
    prev=a[r,np.maximum(index-1,0)].reshape(best.shape)
    nxt=a[r,np.minimum(index+1,len(SHIFT)-1)].reshape(best.shape)
    offset=.25*(nxt-prev)/np.maximum(1.e-8,2.*maximum-prev-nxt)
    delta=SHIFT[best]+offset
    snr=maximum/np.maximum(1.,np.sum(luma*luma,axis=3))
    contrast=np.sqrt(maximum)/NORM[best]
    # A normal close to a nearby second contour is ambiguous. Reject
    # signals whose best fit is a boundary of the sampled search range.
    good=(best>0)&(best<len(SHIFT)-1)&(contrast>=6.)&(snr>=.68)&active[:,:,None]
    base=np.median(np.where(good,delta,0.),axis=2)
    w=good*snr*(np.minimum(1.,contrast/24.))
    w*=np.minimum(1.,.7/np.maximum(abs(delta-base[:,:,None]),.01))
    w*=np.minimum(1.,length[:,:,None]/(2.*len(T)))
    idx=np.take(j,EDGES,axis=1)
    jac=np.einsum("abk,abcik->abci",normals,idx.transpose(0,1,2,4,3))
    D=jac[:,:,0,None,:]*(1.-T[:,None])+jac[:,:,1,None,:]*T[:,None]
    supported=(good.sum(2)>=len(T)//2+1)&(w.sum(2)>2.)
    # Count independent visible boundaries and record their agreement
    # after fitting. Internal edges may be untextured or printed over.
    outline=vis==1
    rms=np.sqrt(np.sum(w*delta**2)/max(1.,w.sum()))
    w*=np.where(outline,1.,.5)[:,:,None]
    info=dict(outside=(supported&outline).sum(1).tolist(),rims=supported.sum(1).tolist(),
        rms_px=float(rms),active=active.sum(1).tolist())
    return D.reshape(-1,6),delta.ravel(),w.ravel(),info


def faces(x):
    # Order corners on the face of each pair that is nearer to the left camera.
    use=x["sides"][0]
    indices=FACE_IDS+np.where(use>0.,BITS,0)[:,None]
    return indices,use!=0.


def depth(data,x,frame):
    """Fixed pixel ray vs. current Q6 intersecting a visible model face."""
    cam=frame.camera
    ids,visible=faces(x)
    uv=x["uv"][0,ids]
    p=x["points"][ids]
    # Exclude samples within one 11-pixel footprint of the silhouette
    # or of a face seam. Do not treat these as reliable plane normals.
    sample=p[:,0:1]+SQUARE[:,0:1]*(p[:,1:2]-p[:,0:1])+SQUARE[:,1:]*(p[:,3:4]-p[:,0:1])
    ij=np.rint(sample[:,:,:2]/sample[:,:,2:]*frame.f+frame.mid).astype(int)
    delta=np.roll(uv,-1,axis=1)-uv
    e=delta[:,:,::-1]*[1.,-1.]/np.maximum(.1,np.linalg.norm(delta,axis=2,keepdims=True))
    sep=np.abs(ij@e.transpose(0,2,1)-np.sum(e*uv,axis=2)[:,None,:])
    core=(np.min(sep,axis=2)>=5.5)&visible[:,None]
    q,c=data[2:]
    xx,yy=ij.transpose(2,0,1)
    z=q[yy,xx]
    rays=np.concatenate(((ij-frame.mid)/frame.f,np.ones((*xx.shape,1))),axis=2)
    norm=x["B"]
    dn=np.zeros((3,3,6))
    dn[1,:,2]=norm[2]/frame.arm
    dn[2,:,2]=-norm[1]/frame.arm
    B0=p[:,0]
    d0=x["J"][ids[:,0]]
    S=np.sum(norm*B0,axis=1)
    valid=(abs(S)>1.e-4)&visible
    S=np.where(valid,S,1.)
    dS=np.einsum("ij,ijk->ik",norm,d0)+np.einsum("ij,ijk->ik",B0,dn)
    fb=cam["fx"]*cam["baseline_mm"]
    pred=fb*np.einsum("ank,ak->an",rays,norm)/S[:,None]
    resid=z/64.-cam["d_cx"]-pred
    der=(fb*(rays@dn)-pred[:,:,None]*dS[:,None,:])/S[:,None,None]
    used=core&valid[:,None]&reliable(z,c[yy,xx])
    matched=used&(abs(resid)<=1.)
    count=matched.sum(1)
    err=abs(resid[used])
    scale=max(.1,float(np.median(err))) if err.size else .5
    # A full patch provides independent measurements only once per
    # support width. Limit the contribution of tiny and grazing faces.
    area=.5*abs((uv[:,:,0]*delta[:,:,1]-uv[:,:,1]*delta[:,:,0]).sum(1))
    samples=area/(11.*11.)
    weak=np.minimum(1.,samples[:,None]/np.maximum(count[:,None],1))
    weights=matched*weak/(1.+(resid/(2.*scale))**2)
    details=dict(n=int(used.sum()),supported=count.tolist(),area_px=area.tolist(),
              median_px=float(np.median(err)) if err.size else None,relative=float(matched.sum()/max(1,used.sum())))
    return der.reshape(-1,6),resid.ravel(),weights.ravel(),details

def equations(x,data,frame,mode):
    a,b,c,e=gradient(data[:2],x)
    J,r,w,d=depth(data,x,frame)
    # Each normalized residual uses a different physical noise model.
    # Units: 0.5 pixel in a line position and 1/8 pixel for Q6.
    c=c*4./np.hypot(1.,b/1.5)
    w=w*(0. if mode=="contours" else 64.)
    L=a.T*c
    R=J.T*w
    H=L@a+R@J
    v=L@b+R@r
    return H,v,e,d


def solve(seed,cam,data,mode="both",steps=7,debug=False):
    """Return only a freshly fitted, observable, stereo-consistent trial."""
    need(mode in ("both","contours"),"mode")
    frame=Frame(seed,cam)
    shape=data[2].shape[::-1]
    p=np.zeros(6)
    x=frame.project(p)
    begin=x["uv"]
    for step in range(steps+1):
        uv=x["uv"]
        need(np.all((uv>=7)&(uv<np.asarray(shape)-8)),"clipped_stereo")
        H,v,edge,ray=equations(x,data,frame,mode)
        need(min(edge["outside"])>=3 and min(edge["rims"])>=4,"missing_rims")
        need(ray["n"]>=12 and ray["relative"]>=.5,"no_raw_support")
        need(np.linalg.matrix_rank(H)==6,"singular")
        d=np.linalg.solve(H+np.diag(np.diag(H))*.006,v)
        move=float(np.linalg.norm(x["d"]@d,axis=-1).max())
        if debug:print(step,edge["rms_px"],ray["median_px"],move,p)
        if move<.05 or step==steps:break
        # Limit by projected displacement only, never pull dimensions back
        # to their seed with a temporal prior.
        p+=d/max(1.,move/2.)
        x=frame.project(p)
    need(np.linalg.norm(x["uv"]-begin,axis=2).max()<=10.,"lost_pose")
    cov=np.linalg.inv(H)
    uncertainty=np.sqrt(np.maximum(0.,np.diag(cov)[3:]))
    dims=x["dims"]
    box=m.geometry(dims[[1,2,0]],x["points"],cam,x["center"],shape)
    return dict(box=box,delta=p.tolist(),ended=bool(move<.05),step_px=move,steps=step,
        sensitivity_pct=(100.*uncertainty/dims).tolist(),edges=edge,depth=ray,
        label="direct_stereo",original_frame_only=True,accuracy_verified=False)
