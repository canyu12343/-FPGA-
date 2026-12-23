"""Local analytic photometric fit for two simultaneous pinhole images.

An unknown ink pattern and sloping illumination make the assumption of one
grey level per wall fragile. Divide a fixed aperture into short cells along
nearby projected segments. In each cell solve for independent levels of
all visible surfaces and the background. Remove those nuisance parameters
before computing any motion. The area fraction of a partly covered pixel
still comes from the *whole prism*, including the lid and both side walls.
"""
import numpy as np
from geometry_v11.panels import need
from geometry_v11.joint import lines
import pixel_prism as image


def arrange(pixels,uv,faces):
    # No reassignment during optimization. The same measured rays contribute
    # at every iteration, including the measurements next to a thin top.
    indices=np.unique(np.sort(np.stack((faces,np.roll(faces,-1,axis=1)),axis=2)
                              .reshape(-1,2),axis=1),axis=0)
    a=uv[indices[:,0]]
    line=uv[indices[:,1]]-a
    length=np.linalg.norm(line,axis=1)
    need(min(length)>.25,"edge_on_lid")
    u=(pixels[:,0,None]-a[:,0])*line[:,0]+(pixels[:,1,None]-a[:,1])*line[:,1]
    u=np.clip(u/(length*length),0.,1.)
    d2=(pixels[:,0,None]-a[:,0]-line[:,0]*u)**2+(pixels[:,1,None]-a[:,1]-line[:,1]*u)**2
    closest=np.argmin(d2,axis=1)
    count=np.maximum(1,np.rint(length/19.).astype(int))
    start=count.cumsum()-count
    t=u[np.arange(len(pixels)),closest]
    bin_id=start[closest]+np.minimum((t*count[closest]).astype(int),count[closest]-1)
    order=np.argsort(bin_id,kind="stable")
    _,first,which=np.unique(bin_id[order],return_index=True,return_inverse=True)
    return order,first,which.ravel()


def mix(fraction):
    return np.column_stack((fraction,1.-fraction.sum(1)))


def jacobian(faces,detail,levels):
    start,end,n=detail
    out=np.zeros((16,len(levels)))
    for i,quad in enumerate(faces):
        delta=levels[:,i]-levels[:,-1]
        for j,k in enumerate(quad):
            prev=(j-1)%4
            u=delta*start[i,j]
            v=delta*end[i,prev]
            out[2*k]+=u*n[i,j,0]+v*n[i,prev,0]
            out[2*k+1]+=u*n[i,j,1]+v*n[i,prev,1]
    return out.T


def reduce_cubic(A,b,first):
    # Contiguous cells permit one tiny linear system per cell and no full
    # image-sized design matrix. Shape is (n_cells, n_layers, n_channels).
    return np.add.reduceat(A[:,:,None]*b[:,None,:],first,axis=0)


class Cells:
    def __init__(self,exposure,uv):
        self.faces=exposure.faces
        order,self.begin,self.zone=arrange(exposure.pixels,uv,self.faces)
        self.pixels=exposure.pixels[order]
        self.signal=exposure.signal[order]
        self.n=len(self.faces)+1
        self.ridge=.10
        self.regular=self.ridge*np.eye(self.n)
        self.prior=np.full(self.n,np.median(self.signal))

    def eliminate(self,A,w,rhs):
        AA=reduce_cubic(A*w[:,None],A,self.begin)+self.regular
        return np.linalg.solve(AA,rhs)

    def model(self,uv,sigma,seed=None,cycles=3):
        f,detail=image.cover(self.pixels,uv,self.faces,sigma)
        A=mix(f)
        y=self.signal
        def residual(l):
            return np.einsum("ij,ij->i",A,l[self.zone])-y
        w=image.robust(residual(seed))[1] if seed is not None else np.ones_like(y)
        for i in range(cycles):
            rhs=np.add.reduceat(A*(w*y)[:,None],self.begin,axis=0)
            colors=self.eliminate(A,w,(rhs+self.ridge*self.prior)[:,:,None])[:,:,0]
            error=residual(colors)
            loss,w=image.robust(error)
        loss+=.5*self.ridge*np.sum((colors-self.prior)**2)
        return loss,colors,A,error,w,detail

    def normal(self,uv,sigma,du,seed=None):
        loss,levels,A,error,w,detail=self.model(uv,sigma,seed)
        J=jacobian(self.faces,detail,levels[self.zone])@du
        M=reduce_cubic(A*w[:,None],J,self.begin)
        detrend=self.eliminate(A,w,M)
        # The Schur complement eliminates radiance while retaining the
        # information corresponding to its small conditioning penalty.
        cross=np.einsum("kpi,kpj->ij",M,detrend)
        H=(J.T*w)@J-cross
        residual=reduce_cubic(A*w[:,None],error[:,None],self.begin)[:,:,0]
        residual+=self.ridge*(levels-self.prior)
        g=J.T@(w*error)-np.einsum("kpi,kp->i",detrend,residual)
        return loss,levels,H,g


class LensPose(image.Pose):
    def __init__(self,c,seed,kind):
        super().__init__(c,seed)
        need(kind in ("sides","hinge","free"),"unsupported_axis")
        self.kind=kind

    def prior(self,x,p,basis):
        p0=super().prior(x,p,basis)
        angles=x[3:6]
        if self.kind=="sides":restrict=angles/.0001
        elif self.kind=="hinge":restrict=np.cross(angles,self.axes[0])/.0001
        else:restrict=np.zeros(3)
        # A contour measurement can move a little, even if it is a poor
        # explanation of the observed grey levels. Count each corner once.
        dxy=lines.projection(p,self.c.cam)[0]-self.proj[0]
        return np.concatenate((p0,restrict,dxy.ravel()/2.2))


class LocalImage(image.Objective):
    def __init__(self,c,ev,seed,kind,limit=3600):
        super().__init__(c,ev,seed,limit=limit)
        self.pose=LensPose(c,seed,kind)
        self.eyes=[Cells(e,uv) for e,uv in zip(self.eyes,self.pose.proj)]

    def fit(self):
        x=np.zeros(10)
        damping=.03
        accepted=0
        stages=[]
        for initial in (1.55,None):
            if initial:
                sigma=[initial]*2
            else:
                uv=self.pose.eval(x)[1]
                sigma=[min((.75,1.,1.25,1.55),key=lambda s:eye.model(uv[j],s)[0])
                       for j,eye in enumerate(self.eyes)]
            for _ in range(7):
                old,H,g,levels=self.step(x,sigma)
                improved=False
                for k in range(5):
                    delta=-np.linalg.solve(H+damping*np.diag(.05+np.minimum(200.,H.diagonal())),g)
                    delta/=max(1.,np.linalg.norm(delta)/4.)
                    trial=x+delta
                    cost=self.check(trial,sigma,levels)
                    if cost<old:
                        x=trial
                        accepted+=1
                        improved=True
                        damping=max(.0005,damping*.4)
                        break
                    damping=min(80.,damping*4.)
                if not improved or np.linalg.norm(delta)<.02:break
            stages.append(round(float(min(old,cost)),4))
            damping=min(.10,damping)
        return x,dict(footprint=sigma,steps=accepted,objective=stages)
