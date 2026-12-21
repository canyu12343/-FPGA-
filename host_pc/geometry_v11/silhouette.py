"""Measure all three spans again from fresh projected edges on a fixed workbench.

The empty exposure, table, sensor spread and right-eye vertical registration
are shared. The reference pose provides the initial search only. There is no
prior, penalty or fixed constraint on the three current dimensions. Every
output must be supported independently in both eyes and by raw hardware Q6.
"""
import numpy as np
import cv2
from . import measure as m, direct_box as direct, fixed_session as fs, optical_native
from .panels import need

OFFSET=np.arange(-6,7)


def contour(uv):
    hull=cv2.convexHull(uv.astype("f"),returnPoints=False).ravel()
    hull=np.roll(hull,-int(hull.argmin()))
    return np.column_stack((hull,np.roll(hull,-1)))


def detect(image,cal,uv):
    """Scan native integer pixels along the less tangential sensor axis."""
    back,dx,dy,sigma,noise,texture,delta=cal
    v=uv+[0.,delta]
    pairs=contour(v)
    a,b=v[pairs[:,0]],v[pairs[:,1]]
    d=b-a
    lengths=np.linalg.norm(d,axis=1)
    need((lengths>.1).all() and np.min(v)>7 and np.max(v-image.shape[::-1])<-8,"clipped_stereo")
    normals=d[:,::-1]*[-1.,1.]/lengths[:,None]
    # Above four samples per edge, cap the number of independent strips.
    # Restrict the fit to the interior of segments near corners.
    n=np.maximum(0,np.minimum(48,np.floor(lengths-4.).astype(int)))
    i=np.repeat(np.arange(len(a)),n)
    need(len(i)>=20,"short_contour")
    off=np.arange(len(i))-np.repeat(n.cumsum()-n,n)
    t=2./lengths[i]+(1.-4./lengths[i])*(off+.5)/n[i]
    center=a[i]+d[i]*t[:,None]
    nearest=np.rint(center).astype("i")
    normal=normals[i]
    axis=np.eye(2,dtype=np.int32)[np.argmax(abs(normal),axis=1)]
    grid=nearest[:,None,:]+axis[:,None,:]*OFFSET[:,None]
    x,y=grid.transpose(2,0,1)
    signed=np.einsum("nkd,nd->nk",grid-center[:,None],normal)
    grad=dx[y,x]*normal[:,0,None]+dy[y,x]*normal[:,1,None]
    strip=np.stack((signed,image[y,x],back[y,x],grad),axis=2)
    est=optical_native.estimate(strip,sigma,noise,texture)
    shift,std,contrast=est[:,:3].T
    use=(std>0)&(std<1.)&(abs(contrast)>4.*noise)&(abs(shift)<3.)
    coverage=np.bincount(i[use],minlength=len(a))
    # A still image of a printed line must not certify a missing side.
    need(sum(coverage>=4)>=4,"insufficient_contours")
    weights=use/(std**2+.15**2)
    pts=nearest+normal*(shift-signed[:,6])[:,None]-[0.,delta]
    return pts,pairs[i],weights,i


def equation(reading,u,J):
    pts,ends,weights,group=reading
    a,b=ends.T
    d=u[b]-u[a]
    length=np.linalg.norm(d,axis=1)
    need((length>.1).all(),"collapsed_edge")
    n=d[:,::-1]*[-1.,1.]/length[:,None]
    p=pts-u[a]
    t=(p*d).sum(1)/(length**2)
    diff=(p*n).sum(1)
    j=np.einsum("ni,nij->nj",n,J[a]+(J[b]-J[a])*t[:,None,None])
    robust=weights/np.hypot(1.,diff/.35)
    return j,diff,robust,group


def optimize(data,frame,init,cal,*,use_depth):
    p=np.array(init,dtype=float)
    need(p.shape==(6,) and np.isfinite(p).all(),"bad_pose")
    source=frame.project(p)
    reads=[detect(a,b,c) for a,b,c in zip(data[:2],cal,source["uv"],strict=True)]
    for step in range(10):
        state=frame.project(p)
        uv=state["uv"]
        need((uv>6.).all() and np.max(uv-data[0].shape[::-1])<-7.,"clipped_stereo")
        need(np.max(np.linalg.norm(uv-source["uv"],axis=2))<4.,"unbounded_motion")
        H=np.zeros((6,6))
        g=np.zeros(6)
        stats=[]
        for eye in range(2):
            need(np.array_equal(contour(uv[eye]),contour(source["uv"][eye])),"changed_visibility")
            j,r,w,groups=equation(reads[eye],uv[eye],state["d"][eye])
            W=j.T*w
            H+=W@j
            g+=W@r
            good=(w>0.)&(abs(r)<.85)
            stats.append(dict(accepted=int(good.sum()),edges=int((np.bincount(groups[good])>=4).sum()),
                           support=float(np.mean(good)),p50=float(np.median(abs(r[w>0.])))))
        need(np.linalg.cond(H)<1.e7,"singular_outline")
        if use_depth:
            j,r,w,_=direct.depth(data,state,frame)
            W=j.T*(64.*w)
            H+=W@j
            g+=W@r
        d=np.linalg.solve(H,g)
        motion=float(np.max(np.linalg.norm(state["d"]@d,axis=2)))
        need(np.isfinite(motion),"nonfinite_step")
        if motion<.005:break
        need(step<9,"nonconvergent")
        p+=d/max(1.,motion)
    need(all(s["support"]>=.5 and s["edges"]>=4 and s["p50"]<.5 for s in stats),"weak_registration")
    dims=state["dims"]
    b=m.geometry(dims[[1,2,0]],state["points"],frame.camera,state["center"],data[0].shape[::-1])
    proof=fs.depth_proof(b,data,frame.camera)
    return dict(box=b,stats=stats,depth_proof=proof,steps=step+1,p=p.tolist(),
                inherited_dimensions=False,accuracy_verified=False)


class Workbench:
    def __init__(self,observation,cam):
        value,pack=observation
        need(value["converged"],"not_converged")
        data,rec,blank,model=pack
        fs.depth_proof(value["box"],data,cam)
        self.frame=direct.Frame(value["box"],cam)
        self.shape=data[0].shape
        fit=model["stats"]
        self.cal=[]
        for eye,ref in enumerate(blank):
            dx,dy=(cv2.Sobel(ref,cv2.CV_32F,1-i,i,ksize=3,scale=.125) for i in (0,1))
            self.cal.append((ref,dx,dy,float(fit["blur"]),max(2.15,float(rec["reference"][eye]["noise"])),
                         float(fit["eyes"][eye]["sigma"]),eye*float(rec["desk"]["shift_y_px"])))

    def measure(self,data,init,*,use_depth):
        need(self.shape==data[0].shape and all(a.shape==self.shape for a in data),"profile_change")
        return optimize(data,self.frame,init,self.cal,use_depth=use_depth)
