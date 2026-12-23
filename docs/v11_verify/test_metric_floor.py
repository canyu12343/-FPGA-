"""Independent Euclidean construction of two-eye floor homographies."""
import dev_pixels
from dev_pixels import np,cv2,require
from geometry_v11 import panels,field_corner as fc,measure
from bench_room import CAM
from geometry_v11.quality import metric_floor as mf


def setup(cam,pitch,roll,height):
    a,r=np.deg2rad([pitch,roll])
    normal=np.array([np.sin(r)*np.cos(a),-np.cos(r)*np.cos(a),-np.sin(a)])
    desc=dict(normal=normal.tolist(),height_mm=height,sigma_px=.055)
    x,y=np.meshgrid(np.arange(640.),np.arange(480.))
    d=-cam["fx"]*cam["baseline_mm"]/height*(normal[0]*(x-cam["cx"])/cam["fx"]+
       normal[1]*(y-cam["cy"])/cam["fy"]+normal[2])+cam["d_cx"]
    true=(d>2.)&(d<=93.)
    q=np.where(true,np.rint(d*64.),0).astype("u2")
    return mf.Floor.build(desc,cam,(q,true))


def pairs(ref,now,pose,seed):
    rng=np.random.default_rng(seed)
    c,t=ref.c,now.c
    origin=np.array([0.,0.,0.])
    received=[]
    for eye in (0,1):
        u=rng.uniform([12.,15.],[628.,463.],(500,2))
        rays=panels.rays(u+[eye*c.cam["d_cx"],0.],c.cam)
        center=origin+[eye*c.B,0.,0.]
        distance=-(c.h+c.n@center)/(rays@c.n)
        ids=(distance>200.)&(distance<3000.)
        a=center+rays[ids]*distance[ids,None]
        rot=cv2.Rodrigues(np.array([0.,0.,pose[0]]))[0]
        flat=np.stack([a@c.u,a@c.t,np.zeros(len(a))],1)
        transformed=flat@rot.T+np.r_[pose[1:],0.]
        p=transformed[:,:2]@np.stack((t.u,t.t))-t.h*t.n
        v=panels.project(p,t.cam,eye)
        ids2=((v>14.)&(v<[626,466])).all(1)
        paired=np.c_[u[ids][ids2],v[ids2]]
        check=mf.apply(mf.transfers(ref,now,pose)[eye],paired[:,:2])
        require(abs(check-paired[:,2:]).max()<1.e-7,"projection mismatch")
        received.append(np.c_[paired,np.full(len(paired),float(eye))])
    return np.concatenate(received)


def fails(fn):
    try:fn()
    except measure.NUMERIC:return
    raise AssertionError("invalid reference admitted")


def accepted(a,b,q):
    p,proof=mf.certify(a,b,q)
    mf.select(proof)
    return p


def run():
    cv2.setNumThreads(1)
    errors=[]
    for i in range(6):
        cam=dict(CAM,fy=600.+3*i,d_cx=-.34*i)
        pitch=11.+4*i
        a=setup(cam,pitch,2.,420.)
        b=setup(cam,pitch+1.,1.5,417.)
        vec=np.array([np.deg2rad(-3.+i),22.-5.*i,11.+i])
        q=pairs(a,b,vec,592+i)
        p=accepted(a,b,q)
        require(np.max(abs(p-vec))<1.e-5,"recovery")
        noisy=q.copy()
        rng=np.random.default_rng(921+i)
        noisy[:,:4]+=rng.normal(0.,.18,noisy[:,:4].shape)
        noisy[::7,2:4]+=rng.uniform(-20.,20.,noisy[::7,2:4].shape)
        p=accepted(a,b,noisy)
        err=np.linalg.norm(mf.residual(a,b,q,p),axis=1)
        errors.append(np.percentile(err,95))
        altered=q.copy()
        altered[altered[:,4]==1,3]+=3.
        fails(lambda:accepted(a,b,altered))
        fails(lambda:accepted(a,b,q[q[:,4]==0]))
        fails(lambda:accepted(a,b,q[q[:,0]<130.]))
        far=setup(cam,pitch+9.,1.,410.)
        fails(lambda:accepted(a,far,q))
        extreme=np.array([0.,80.,0.])
        displaced=pairs(a,b,extreme,390+i)
        fails(lambda:accepted(a,b,displaced))
    require(max(errors)<.13,"projection error")
    print("Euclidean projection and pose PASS",np.round(errors,4))
    print("rejected 30 cases of eye slip, single eye, local, tilt and displacement")


if __name__=="__main__":run()
