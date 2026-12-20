"""Analytic projection and rejection tests. No scene archives used."""
import dev_control
from observed_cuboid_v9 import (measure,entrance,project,rot,sensor_loss,contour_box)
from plane_alignment_v9 import _offset
import numpy as np
import cv2


def check_slab(q,n,b,basis,cam):
    # Invert synthetic corner rays, independent of image contrast or masks.
    R=rot(q[2])
    uv=project(q,n,b,basis,cam,0)
    ray=np.column_stack(((uv-cam[2:4])/cam[:2],np.ones(len(uv))))
    base=(ray@basis@R)/(-ray@n)[:,None]
    mn=np.maximum(base.min(0)*b,base.min(0)*(b-q[5]))
    mx=np.minimum(base.max(0)*b,base.max(0)*(b-q[5]))
    assert np.allclose(mx-mn,q[3:5],atol=1.e-8)
    assert np.allclose(((mx+mn)*.5)@R.T,q[:2],atol=1.e-8)
    # Independent slab ray intersection in box coordinates. Include a
    # camera horizontally within a footprint slab as well as oblique views.
    center=np.mean(uv,axis=0)
    sample=.6*uv+.4*center
    rays=np.column_stack(((sample-cam[2:4])/cam[:2],np.ones(len(sample))))
    v=np.column_stack((rays@basis@R,rays@n))
    o=np.r_[-q[:2]@R,b-q[5]*.5]
    t0=(-.5*q[3:]-o)/v
    t1=(.5*q[3:]-o)/v
    front=np.max(np.minimum(t0,t1),axis=1)
    assert np.all(front>0) and np.all(front<=np.min(np.maximum(t0,t1),axis=1))
    expected=cam[0]*cam[4]/front
    np.testing.assert_allclose(entrance(q,rays,cam[0]*cam[4],basis,n,b),expected,atol=1.e-8)
    assert not sensor_loss(uv,sample,np.ones(8)).any()
    assert np.all(sensor_loss(uv,sample,-np.ones(8))<0)
    # At the same physical corners d = fB/Z + dcx, y must stay constant.
    uv2=project(q,n,b,basis,cam,1)
    zz=np.array([(-b+k*q[5])/(m@n) for m,k in zip(ray,[0,1]*4)])
    np.testing.assert_allclose(uv[:,0]-uv2[:,0],cam[0]*cam[4]/zz+cam[5],atol=1.e-8)
    np.testing.assert_allclose(uv[:,1],uv2[:,1])


def check_offset():
    y,x=np.indices((130,260))
    use=(x>25)&(x<230)&(y>10)&(y<120)
    a,b=np.nonzero(use)
    def image(x):
        return np.rint(125.+54.*np.sin(.49*x+.34*y)+32.*np.cos(.76*x-.17*y)).astype("uint8")
    for dx in (-.04,-.012,.012,.04):
        l=image(x)
        r=image(x+11.3+dx)
        shift,meta=_offset((l,r),a,b,np.full(l.shape,11.),1.,.30,.033,0.)
        assert abs(meta["delta"]-dx)<.004,meta
        assert abs(shift-(1+dx/11))<.004/11
    mono=np.full((130,260),90,dtype="uint8")
    try:_offset((mono,mono),a,b,np.full(mono.shape,11.),1.,.30,.033,0.)
    except ValueError as exc:assert str(exc)=="weak_texture"
    else:raise AssertionError("textureless offset accepted")


def check_phase_sweep():
    y,x=np.indices((96,220))
    a,b=np.nonzero((x>24)&(x<198)&(y>9)&(y<84))
    errors=[]
    for freq in [.3,.55,.85,1.3,1.65,1.9]:
        def image(u):
            return np.rint(125.+54.*np.sin(freq*u+.34*y)+32.*np.cos(.81*freq*u-.15*y)).astype("uint8")
        for phase in [-.47,-.25,0.,.06,.17,.35,.47]:
            for dx in [-.04,.012,.04]:
                pred,meta=_offset((image(x),image(x+11.+phase+dx)),a,b,np.full(x.shape,11.),1.,phase,.033,0.)
                errors.append(abs(meta["delta"]-dx))
    assert max(errors)<.004
    print(f"PASS {len(errors)} phase/frequency samples, worst offset error {max(errors):.7f} px")


def main():
    rng=np.random.default_rng(92026)
    for i in range(512):
        pitch=np.deg2rad(rng.uniform(14,88))
        n=np.array([0.,-np.cos(pitch),-np.sin(pitch)])
        ex=np.cross(n,[1.,0.,0.])
        ex/=np.linalg.norm(ex)
        basis=np.column_stack((ex,np.cross(n,ex)))
        target=np.array([rng.uniform(-60,60),rng.uniform(-10,10),rng.uniform(850,3300)])
        q=np.r_[target@basis,rng.uniform(-np.pi,np.pi),rng.uniform(14,220,3)]
        b=q[5]*.5-n@target
        cam=(1172.,1150.,637.,372.,30.4,rng.uniform(-3.,3.))
        check_slab(q,n,b,basis,cam)
    check_offset()
    check_phase_sweep()
    for invalid in (0,65535):
        L=np.zeros((480,640),np.uint8)
        result=measure(L,L,np.full_like(L,invalid,dtype="uint16"),fx=586.,fy=586.,cx=320.,cy=240.,
                       baseline_mm=30.4,d_cx=-8.)
        assert not result["valid"] and not result["publishable"]
    print("PASS 512 random perspective intervals, visible slabs, d_cx, symmetric offsets and invalid-depth rejection")


if __name__=="__main__":main()

