"""Warm-start a six-parameter measurement. Preserve the sealed reference estimator.

The incoming pose is an initialization only. Each output requires its own
two-eye line fit and Q6 evidence and has three freely re-estimated spans.
The table, registration and optical parameters come from a fixed capture.
"""
import numpy as np
from . import silhouette,table_native,measure as m
from .silhouette import contour,equation,OFFSET
from .panels import need


def detect(image,cal,uv,table):
    """Scan native integer pixels along the less tangential sensor axis."""
    back,dx,dy,_,noise,_,delta=cal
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
    est=table.estimate(strip)
    shift,std,contrast=est[:,:3].T
    use=(std>0)&(std<1.)&(abs(contrast)>4.*noise)&(abs(shift)<3.)
    coverage=np.bincount(i[use],minlength=len(a))
    # A still image of a printed line must not certify a missing side.
    need(sum(coverage>=4)>=4,"insufficient_contours")
    weights=use/(std**2+.15**2)
    pts=nearest+normal*(shift-signed[:,6])[:,None]-[0.,delta]
    return pts,pairs[i],weights,i


def optimize(data,frame,init,cal,profiles):
    p=np.array(init,dtype=float)
    need(p.shape==(6,) and np.isfinite(p).all(),"bad_pose")
    source=frame.project(p)
    ids=[contour(uv) for uv in source["uv"]]
    reads=[detect(a,b,c,d) for a,b,c,d in zip(data[:2],cal,source["uv"],profiles,strict=True)]
    for step in range(10):
        state=frame.project(p) if step else source
        uv=state["uv"]
        need((uv>6.).all() and np.max(uv-data[0].shape[::-1])<-7.,"clipped_stereo")
        need(np.max(np.linalg.norm(uv-source["uv"],axis=2))<4.,"unbounded_motion")
        H=np.zeros((6,6))
        g=np.zeros(6)
        stats=[]
        for eye in range(2):
            need(step==0 or np.array_equal(contour(uv[eye]),ids[eye]),"changed_visibility")
            j,r,w,groups=equation(reads[eye],uv[eye],state["d"][eye])
            W=j.T*w
            H+=W@j
            g+=W@r
            good=(w>0.)&(abs(r)<.85)
            stats.append(dict(accepted=int(good.sum()),edges=int((np.bincount(groups[good])>=4).sum()),
                           support=float(np.mean(good)),p50=float(np.median(abs(r[w>0.])))))
        need(np.linalg.cond(H)<1.e7,"singular_outline")
        d=np.linalg.solve(H,g)
        motion=float(np.max(np.linalg.norm(state["d"]@d,axis=2)))
        need(np.isfinite(motion),"nonfinite_step")
        if motion<.005:break
        need(step<9,"nonconvergent")
        p+=d/max(1.,motion)
    need(all(s["support"]>=.5 and s["edges"]>=4 and s["p50"]<.5 for s in stats),"weak_registration")
    dims=state["dims"]
    b=m.geometry(dims[[1,2,0]],state["points"],frame.camera,state["center"],data[0].shape[::-1])
    proof=table_native.witness(b,data,frame.camera)
    return dict(box=b,stats=stats,depth_proof=proof,steps=step+1,p=p.tolist(),
                inherited_dimensions=False,accuracy_verified=False)


class LiveFit:
    @classmethod
    def from_capture(cls,observation,cam):
        return cls(silhouette.Workbench(observation,cam))

    def __init__(self,work):
        self.frame=work.frame
        self.shape=work.shape
        self.cal=work.cal
        self.tables=[table_native.Profile(*v[3:6]) for v in self.cal]

    def measure(self,data,pose):
        need(len(data)==4 and all(t.shape==self.shape for t in data),"profile_change")
        init=np.array(pose,float,copy=True)
        need(init.shape==(6,) and max(abs(init[3:]))==0.,"pose_only")
        return optimize(data,self.frame,init,self.cal,self.tables)
