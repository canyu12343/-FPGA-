"""Independent binocular outline/plane measurement with no empty-desk image.

This module is an experiment. The previous solid determines the ROI and
search coordinates only. The free-body version re-estimates six pose and
three size parameters and does not use the original desk or body normal.
"""
from functools import lru_cache
import cv2
import numpy as np
from scipy.special import ndtr
from udp_contest_v9 import reliable
from . import direct_box as direct,measure as m,table_native
from .panels import need
from .silhouette import contour,equation

SAMPLES=np.arange(-6,7)
SHIFTS=np.arange(-3.5,3.501,.25)
BLUR=np.array([.65,1.,1.5,2.])
SIGNS=direct.CODE-[.5,0.,0.]


@lru_cache(maxsize=1)
def kernels():
    # With two unknown radiances, a centered, unit-norm transition
    # eliminates both by variable projection. Profile the unknown blur too.
    v=ndtr((SAMPLES[None,None,:]-SHIFTS[None,:,None])/BLUR[:,None,None])
    v-=v.mean(2,keepdims=True)
    power=np.linalg.norm(v,axis=2)
    return np.ascontiguousarray((v/power[:,:,None]).reshape(-1,len(SAMPLES)).T),power


def transition(pixels):
    a=np.asarray(pixels,float)
    need(a.ndim==2 and a.shape[1]==len(SAMPLES) and len(a)>0 and np.isfinite(a).all(),"strip")
    a=a-a.mean(1,keepdims=True)
    power=np.einsum("ij,ij->i",a,a)
    templates,scale=kernels()
    score=np.square(a@templates)
    rows=np.arange(len(a))
    k=np.argmax(score,axis=1)
    mode,i=np.divmod(k,len(SHIFTS))
    best=score[rows,k]
    lo,hi=score[rows,np.maximum(0,k-1)],score[rows,np.minimum(score.shape[1]-1,k+1)]
    curve=2.*best-lo-hi
    ok=(curve>0.)&(i>0)&(i<len(SHIFTS)-1)
    offset=SHIFTS[i]+.125*np.clip((hi-lo)/np.maximum(1.e-9,curve),-1.,1.)
    fraction=best/np.maximum(power,1.)
    contrast=np.sqrt(best)/scale[mode,i]
    # Uncertainty from residual noise and local curvature, in axis pixels.
    sigma2=np.maximum(2.**2,(power-best)/9.)
    var=2.*(.25**2)*sigma2/np.maximum(curve,1.e-6)
    good=ok&(fraction>=.68)&(contrast>=6.)&(var<=1.)
    return offset,good,var,contrast,fraction


def acquire(image,uv):
    """Sample horizontal or vertical strips on the native rectified lattice."""
    ids=contour(uv)
    a,b=uv[ids[:,0]],uv[ids[:,1]]
    d=b-a
    length=np.linalg.norm(d,axis=1)
    need((length>.1).all() and len(a)>=5,"missing_side")
    normals=d[:,::-1]*[-1.,1.]/length[:,None]
    # Stay clear of geometric corners. Sample distinct strips, not interpolants.
    n=np.minimum(48,np.maximum(0,np.floor(length-6.).astype(int)))
    group=np.repeat(np.arange(len(a)),n)
    need(len(group)>=20,"short_contour")
    k=np.arange(len(group))-np.repeat(n.cumsum()-n,n)
    t=(3.+(length[group]-6.)*(k+.5)/n[group])/length[group]
    query=np.rint(a[group]+d[group]*t[:,None]).astype("i")
    normal=normals[group]
    axis=np.eye(2,dtype="i")[np.argmax(abs(normal),axis=1)]*np.sign(normal).astype("i")
    grid=query[:,None]+axis[:,None]*SAMPLES[:,None]
    need(grid.min()>=0 and (grid<image.shape[::-1]).all(),"clipped_stereo")
    x,y=grid.transpose(2,0,1)
    shift,ok,var,contrast,fraction=transition(image[y,x])
    points=query+axis*shift[:,None]
    direction=np.einsum("ij,ij->i",normal,axis)
    # Observations are normal distances. Two endpoints on the same
    # horizontal/vertical scanline are not independent evidence.
    test=group*4096+np.where(axis[:,0]!=0,query[:,1],query[:,0])
    unique=np.r_[True,test[1:]!=test[:-1]]
    w=ok*unique*fraction/(.15**2+direction**2*var)
    valid=w>0.
    need(sum(np.bincount(group[valid],minlength=len(ids))>=4)>=4,"insufficient_contours")
    return points,ids[group],w,group


def cross_derivative(vector,arm):
    return np.cross(np.eye(3)[None],vector[:,None,:]).transpose(0,2,1)/arm


class Free:
    """Local nine-variable updates in mm, with scaled rotations."""
    def __init__(self,frame,x):
        self.frame=frame
        self.center=x["center"].copy()
        self.base=x["B"].copy()
        self.dims=x["dims"].copy()

    def apply(self,p):
        self.center+=p[:3]
        rotation=cv2.Rodrigues(p[3:6]/self.frame.arm)[0]
        self.base=self.base@rotation.T
        self.dims+=p[6:]

    def project(self):
        arm=self.frame.arm
        C,B,size=self.center,self.base,self.dims
        need(min(size)>2.5,"negative_span")
        v=(SIGNS*size)@B
        pts=C+v
        need(pts[:,2].min()>0.,"behind")
        J=np.zeros((8,3,9))
        J[:,:,:3]=np.eye(3)
        J[:,:,3:6]=cross_derivative(v,arm)
        J[:,:,6:]=SIGNS[:,None,:]*B.T
        dn=np.zeros((3,3,9))
        dn[:,:,3:6]=cross_derivative(B,arm)
        rel=pts[None]-self.frame.origins[:,None]
        z=rel[:,:,2:]
        n=rel[:,:,:2]/z
        uv=n*self.frame.f+self.frame.mid
        uv[1,:,0]-=self.frame.camera["d_cx"]
        duv=(J[None,:,:2,:]-n[:,:,:,None]*J[None,:,2:3,:])*(self.frame.f/z)[:,:,:,None]
        coord=(self.frame.origins-C)@B.T
        sides=np.where(abs(coord)>.5*size,np.sign(coord),0.)
        return dict(points=pts,center=C.copy(),dims=size.copy(),B=B,uv=uv,d=duv,J=J,dn=dn,sides=sides)

def rays(data,x,frame):
    """Choose distinct, observed surface rays beyond the 11x11 boundary halo."""
    ids,vis=direct.faces(x)
    q,c=data[2:]
    facets=[]
    for a in np.flatnonzero(vis):
        corners=x["points"][ids[a]]
        u=x["uv"][0,ids[a]]
        P=(corners[0]+direct.SQUARE[:,0:1]*(corners[1]-corners[0])
                        +direct.SQUARE[:,1:]*(corners[3]-corners[0]))
        samples=np.rint(P[:,:2]/P[:,2:]*frame.f+frame.mid).astype("i")
        vec=np.roll(u,-1,axis=0)-u
        normal=vec[:,::-1]*[1.,-1.]/np.maximum(.1,np.linalg.norm(vec,axis=1)[:,None])
        sep=np.min(abs(samples@normal.T-(normal*u).sum(1)),axis=1)
        y,xp=samples.T[::-1]
        valid=(sep>=5.5)&reliable(q[y,xp],c[y,xp])
        if not valid.any():continue
        use=samples[valid]
        window=(use[:,1]//11)*1024+(use[:,0]//11)
        _,idx=np.unique(window,return_index=True)
        col,row=use[idx].T
        ray=np.column_stack(((use[idx]-frame.mid)/frame.f,np.ones(len(idx))))
        goal=q[row,col]/64.-frame.camera["d_cx"]
        facets.append((a,ids[a,0],ray,goal))
    need(facets,"no_valid_rays")
    return facets


def residual(x,frame,facets):
    # R.D(d) = n.P for each planar patch. Differentiate disparity along
    # *fixed* pixel rays. Do not resample or invent any Q6 values.
    fb=frame.camera["fx"]*frame.camera["baseline_mm"]
    derivatives=[]
    errors=[]
    for face,j,ray,truth in facets:
        normal=x["B"][face]
        dn=x["dn"][face]
        base=x["points"][j]
        proj=float(normal@base)
        need(abs(proj)>1.e-4,"grazing_incidence")
        dp=normal@x["J"][j]+base@dn
        pred=fb*(ray@normal)/proj
        errors.append(truth-pred)
        derivatives.append((fb*ray@dn-pred[:,None]*dp)/proj)
    return np.vstack(derivatives),np.concatenate(errors)


def supported(x,shape):
    uv=x["uv"]
    need(np.isfinite(uv).all() and (uv>7.).all() and np.max(uv-shape)<-8.,"clipped_stereo")
    need(np.min(np.count_nonzero(x["sides"],axis=1))>=2,"missing_side")


def fit(data,frame,p,route):
    need(route in ("table","table_depth","body"),"fit route")
    start=np.array(p,float,copy=True)
    need(start.shape==(6,) and not start[3:].any() and np.isfinite(start).all(),"pose initialization")
    src=frame.project(start)
    shape=data[0].shape[::-1]
    supported(src,shape)
    eyes=[acquire(a,uv) for a,uv in zip(data[:2],src["uv"],strict=True)]
    hulls=[contour(uv) for uv in src["uv"]]
    free=route=="body"
    body=Free(frame,src)
    n=9 if free else 6
    facets=rays(data,src,frame) if route!="table" else []
    for step in range(10):
        x=body.project() if free else frame.project(start)
        supported(x,shape)
        if not free:
            x["dn"]=np.zeros((3,3,6))
            x["dn"][1,:,2]=x["B"][2]/frame.arm
            x["dn"][2,:,2]=-x["B"][1]/frame.arm
        need(np.max(np.linalg.norm(x["uv"]-src["uv"],axis=2))<4.,"lost_contour")
        normal=np.zeros((n,n))
        rhs=np.zeros(n)
        proof=[]
        for i,uv in enumerate(x["uv"]):
            need(np.array_equal(hulls[i],contour(uv)),"changed_visibility")
            J,r,w,line=equation(eyes[i],uv,x["d"][i])
            M=J.T*w
            normal+=M@J
            rhs+=M@r
            keep=(w>0.)&(abs(r)<.85)
            proof.append(dict(used=int(keep.sum()),total=len(line),
                 edges=int(sum(np.bincount(line[keep])>=4)),
                 median=float(np.median(abs(r[w>0.])))))
        if facets:
            J,r=residual(x,frame,facets)
            # 1/8 px nominal disparity noise, Cauchy reweighting.
            w=64./(1.+(r/.25)**2)
            normal+=(J.T*w)@J
            rhs+=(J.T*w)@r
        condition=float(np.linalg.cond(normal))
        need(condition<1.e7,"invisible_span")
        d=np.linalg.solve(normal,rhs)
        move=float(np.linalg.norm(x["d"]@d,axis=-1).max())
        need(np.isfinite(move),"nonfinite_step")
        if move<.005:break
        need(step<9,"nonconvergent")
        d/=max(1.,move)
        if free:body.apply(d)
        else:start+=d
    need(all(v["edges"]>=4 and v["median"]<.5 and v["used"]*2>=v["total"] for v in proof),
         "weak_support")
    b=m.geometry(x["dims"][[1,2,0]],x["points"],frame.camera,x["center"],shape)
    witness=table_native.witness(b,data,frame.camera)
    cov=np.linalg.inv(normal)
    err=np.sqrt(np.maximum(0,np.diag(cov)[-3:]))
    return dict(box=b,method=route,depth_proof=witness,support=proof,steps=step+1,condition=condition,
                rays=sum(len(g[-1]) for g in facets),sensitivity_mm=err.tolist(),
                accuracy_verified=False,inherited_dimensions=False)
