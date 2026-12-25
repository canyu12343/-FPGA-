"""Derivatives of the existing metric cuboid model. No extra data or scene priors.
Both stereo cameras are rectified. An inverse-depth constraint selects the visible
entering face and a silhouette constraint selects its active support line.
"""
import numpy as np
import cv2
from scipy.special import ndtr,owens_t
from silhouette_v71 import VERTICES,rot


def project_jacobian(q,n,b,basis,cam,eye):
    fx,fy,cx,cy,B,dcx=cam
    axes=basis@rot(q[2])
    local=VERTICES[:,:2]*q[3:5]
    xyz=(local@axes.T+basis@q[:2])+(VERTICES[:,2:]*q[5]-b)*n
    xyz[:,0]-=eye*B
    z=xyz[:,2:]
    if np.min(z)<10:raise ValueError("camera_intersection")
    normalized=xyz[:,:2]/z
    j=np.empty((8,3,6))
    j[:,:,:2]=basis
    j[:,:,2]=local[:,0:1]*axes[:,1]-local[:,1:2]*axes[:,0]
    j[:,:,3]=VERTICES[:,0:1]*axes[:,0]
    j[:,:,4]=VERTICES[:,1:2]*axes[:,1]
    j[:,:,5]=VERTICES[:,2:]*n
    scaled=j[:,:2]-normalized[:,:,None]*j[:,2:,:]
    return normalized*[fx,fy]+[cx-eye*dcx,cy],scaled*([fx,fy]/z)[:,:,None]


def entering(q,uv,dot_n,fb,b):
    """Predicted disparity and its Jacobian for fixed camera rays; uv = rays @ basis."""
    R=rot(q[2])
    center=q[:2]@R
    pred=-(fb/(b-q[5]))*dot_n
    jac=np.zeros((len(dot_n),6))
    jac[:,5]=pred/(b-q[5])
    for i,c in enumerate(center):
        sign=1. if c>0 else -1.
        dist=c-.5*sign*q[3+i]
        if c*dist<=0:continue
        scale=fb/dist
        next_d=scale*(uv@R[:,i])
        use=next_d<pred
        if not use.any():continue
        pred[use]=next_d[use]
        ax=R[:,i]
        tangent=R[:,1] if i==0 else -R[:,0]
        dc=np.zeros(6)
        dc[:2]=ax
        dc[2]=q[:2]@tangent
        dc[3+i]=-.5*sign
        jac[use]=(-next_d[use,None]/dist)*dc
        jac[use,2]+=scale*(uv[use]@tangent)
    return pred,jac


def signed_rim(uv,j,coords,sign):
    hull=cv2.convexHull(uv.astype('f'),returnPoints=False).ravel()
    a=uv[hull]
    end=np.roll(hull,-1)
    vec=uv[end]-a
    sq=np.sum(vec*vec,axis=1)
    normals=np.column_stack((-vec[:,1],vec[:,0]))/np.maximum(np.sqrt(sq[:,None]),1.e-6)
    scores=coords@normals.T-np.sum(normals*a,axis=1)
    active=scores.argmin(axis=1)
    value=sign*scores[np.arange(len(active)),active]
    keep=value<0
    jac=np.zeros((len(value),6))
    if keep.any():
        k=active[keep]
        # Differentiate the signed distance to the infinite line, not a clipped segment.
        t=np.sum((coords[keep]-a[k])*vec[k],axis=1)/np.maximum(sq[k],1.e-12)
        start=np.einsum('ij,ijk->ik',normals,j[hull])
        finish=np.einsum('ij,ijk->ik',normals,j[end])
        jac[keep]=-sign[keep,None]*(start[k]+t[:,None]*(finish-start)[k])
    return np.minimum(0.,value),jac


class FixedEdges:
    """One trust-region subproblem. Image line assignments remain fixed for each band."""
    def __init__(self,lines,n,b,basis,cam,rays,di,sd,rim,start,width,locked):
        self.n,self.b,self.basis,self.cam=n,b,basis,cam
        self.fb=cam[0]*cam[4]
        self.rays=rays@basis
        self.dot_n=rays@n
        self.start,self.width,self.locked=start,width,locked
        self.di,self.sd,self.rim=di,sd,rim
        self.weight=np.sqrt(48/len(di))
        self.trust=.8*min(1.,1/(np.sqrt(12)*64*sd))
        self.dist=.2/width
        self.j0=np.diag(self.dist)
        # Compile all image-line interpolation and normals once into a small projection.
        count=sum(len(line[3]) for line in lines)
        self.D=np.zeros((count,32))
        self.target=np.empty(count)
        k=0
        for e,i,j,f,norm,tgt,wt,_ in lines:
            s=slice(k,k+len(f))
            a,c=e*16+2*i,e*16+2*j
            self.D[s,a:a+2]=(1-f[:,None])*norm*wt
            self.D[s,c:c+2]=f[:,None]*norm*wt
            self.target[s]=(tgt@norm)*wt
            k+=len(f)
        self.previous=None

    def evaluate(self,q):
        x=np.append(q,self.start[5]) if self.locked else q
        if self.previous is not None and np.array_equal(x,self.previous):return
        p,j=project_jacobian(x,self.n,self.b,self.basis,self.cam,0)
        right,jr=project_jacobian(x,self.n,self.b,self.basis,self.cam,1)
        both=np.concatenate((p.ravel(),right.ravel()))
        jac=np.concatenate((j.reshape(16,6),jr.reshape(16,6)))
        pixel_err=self.D@both-self.target
        pixel_jac=self.D@jac
        pred,jd=entering(x,self.rays,self.dot_n,self.fb,self.b)
        t=np.tanh((pred-self.di)/(4*self.sd))
        raw,jr=signed_rim(p,j,*self.rim)
        s=np.tanh(raw/.075)
        self.val=np.concatenate((4*pixel_err,4*self.weight*t,self.trust*s,self.dist*(x-self.start)))
        mat=np.concatenate((4*pixel_jac,(self.weight/self.sd)*(1-t*t)[:,None]*jd,
                            (self.trust/.075)*(1-s*s)[:,None]*jr,self.j0))
        self.derivative=mat[:,:len(q)]
        self.previous=x.copy()

    def fun(self,q):
        self.evaluate(q)
        # scipy scales both its residual and its Jacobian in place for robust losses.
        return self.val.copy()

    def jac(self,q):
        self.evaluate(q)
        return self.derivative.copy()


def edge_integrals(pts,uv,sigma):
    """Gaussian polygon integral; evaluate edge moments only within 10 sigma.
    Beyond this distance the missing one-sided normal probability is below 8e-24.
    Keep the angular term of every edge, including distant edges, for each corner.
    """
    t=np.roll(uv,-1,axis=0)-uv
    length=np.linalg.norm(t,axis=1)
    if length.min()<.10:raise ValueError("collapsed_edge")
    n=np.column_stack((-t[:,1],t[:,0]))/length[:,None]
    z=(pts@n.T-np.sum(n*uv,axis=1))/sigma
    zmin=z.min(axis=1)
    alpha=ndtr(zmin)
    near=(zmin>-7.)&((z<7.).sum(axis=1)>1)
    along=(pts@t.T-np.sum(uv*t,axis=1))/length/sigma
    span=length/sigma
    if np.any(near):
        x=z[near]
        close=np.abs(x)<10.
        x0=x[close]
        lo=-along[near]
        hi=span+lo
        inv=np.divide(1.,x,out=np.zeros_like(x),where=x!=0.)
        lo*=inv
        hi*=inv
        # Same operation order as the reference for each contributing endpoint.
        def segment(arg):
            arc=np.arctan(arg)*(.5/np.pi)
            arc[close]-=owens_t(x0,arg[close])
            return arc
        alpha[near]=(segment(hi)-segment(lo)).sum(axis=1)
    use=(abs(z)<10.)&(along>-10.)&(along<span+10.)
    i,j=np.nonzero(use)
    lo=-along[i,j]
    hi=span[j]+lo
    mass=ndtr(hi)-ndtr(lo)
    def density(x):return .3989422804014327*np.exp(-.5*x*x)
    mean=np.divide(density(lo)-density(hi),mass,out=np.zeros_like(mass),where=mass>1.e-13)
    grad=np.zeros_like(z)
    frac=np.zeros_like(z)
    grad[i,j]=density(z[i,j])*mass/sigma
    frac[i,j]=(mean-lo)*sigma/length[j]
    return alpha,grad,frac,n,z


class FixedProjection:
    """Keep scipy's finite differences and the original summation order.
    Only 2 projections per trial; process equal-sized line samples together.
    """
    def __init__(self,lines):
        self.a=np.asarray([8*e+i for e,i,*_ in lines],dtype=np.intp)
        self.b=np.asarray([8*e+k for e,_,k,*_ in lines],dtype=np.intp)
        self.f=np.stack([item[3] for item in lines])[:,:,None]
        self.norm=np.stack([item[4] for item in lines])[:,:,None]
        self.pts=np.stack([item[5] for item in lines])
        self.w=np.array([item[6] for item in lines])[:,None]

    def __call__(self,left,right):
        v=np.concatenate((left,right))
        start=v[self.a]
        pred=start[:,None,:]+self.f*(v[self.b]-start)[:,None,:]
        return (((pred-self.pts)@self.norm)[:,:,0]*self.w).ravel()

