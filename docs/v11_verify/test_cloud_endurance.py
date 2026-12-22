"""Synthetic slot selection and surface diagnostics. No network receiver."""
from types import SimpleNamespace
from cloud_endurance import xyz,face_support,projection,np


def main():
    cam=dict(fx=600.,fy=600.,cx=320.,cy=240.,baseline_mm=30.,d_cx=0.)
    coeff=xyz.coefficients(cam)
    geom=SimpleNamespace(cam=cam,wire=SimpleNamespace(constants=coeff))
    q=np.full((480,640),64*30,'u2')
    c=np.full(q.shape,0xc3,'u1')
    left=[[230,195],[410,195],[410,285],[230,285]]
    face=dict(left=left,corners=[[x-320,y-240,600] for x,y in left])
    def measure():
        slots=xyz.reference(q,c,coeff)
        f=dict(xyz8=slots.tobytes(),xyz_count=int((slots["slot"]<192).sum()))
        n,err=projection(f,q,c,geom)
        return n,err,face_support(f,face)
    count,delta,flat=measure()
    assert count==12792 and max(delta)<.00001
    assert flat["full"]==flat["axes"] and flat["axes"]["median"]==0.
    c[200:281,240:401]&=254
    q[215:260,274:364]=64*36
    n,delta,noisy=measure()
    assert n==count and max(delta)<=.13
    assert noisy["full"]["over10"]>0 and not noisy["axes"].get("over10")
    c.fill(0)
    assert measure()==(0,None,{"full":{"points":0},"axes":{"points":0}})
    print("PASS uniform native Q6, sparse axes, foreign layer and 12792 absent slots",flat,noisy)


if __name__=="__main__":main()
