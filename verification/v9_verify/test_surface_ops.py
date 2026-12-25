"""Subpixel kernel parity on deterministic slanted planes with non-integral parallax."""
import sys,os
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
import surface_ops_v9 as op
from surface_ops_v9 import np,cv2


def run():
    cv2.setNumThreads(1)
    g=np.random.default_rng(180907)
    maximum=0.
    maximum2=0.
    for i in range(16):
        # Shared texture and an affine desk homography with translation and vertical residual.
        h,w=128,204
        y,x=np.indices((h,w))
        fx,fy,cx,cy=619.,626.,100.4,75.9
        cam=(fx,fy,cx,cy,30.397,-.18)
        p=np.r_[g.uniform(-1.2,1.2),g.uniform(2.,8.),g.uniform(4.,31.)]
        dx=g.uniform(-.2,.2)
        dy=g.uniform(-.15,.15)
        a=(120+g.normal(0.,37.,(h,w))).astype("f")
        a=cv2.GaussianBlur(a,(7,7),1.)
        sx=(x+(y-dy-cy)*(p[1]/fy)+p[2]+cam[5]+dx-cx*p[0]/fx)/(1-p[0]/fx)
        b=cv2.remap(a,sx.astype("f"),(y-dy).astype("f"),cv2.INTER_CUBIC,borderMode=cv2.BORDER_REFLECT)
        pair=tuple(np.clip(np.rint(z),0,255).astype("u1") for z in (a,1.06*b+2))
        y,x=np.nonzero((x>38)&(x<w-9)&(y>9)&(y<h-9))
        baseline=op.reference_phase(pair,cam,p,y,x)
        assert abs(baseline["dx"]-dx)<.052 and abs(baseline["vertical"]-dy)<.069
        got=op.phase(pair,cam,p,y,x)
        for k in ("dx","vertical","sigma","rho","noise"):
            maximum=max(maximum,abs(got[k]-baseline[k]))
        assert np.isclose(baseline["effective"],got["effective"],rtol=1.e-4)
        for k in (0.,.8,2.):
            m=g.random((h,w))>.25
            df=cv2.GaussianBlur(a,(7,7),k)
            other=cv2.warpAffine(df,np.float32([[1,0,-.16],[0,1,.02]]),(w,h))
            d=op.motion(df,other,m,max(k,1.))
            z=op.reference_motion(df,other,m,max(k,1.))
            for key in ("dx","dy","error","spread","gain"):
                maximum2=max(maximum2,abs(d[key]-z[key]))
            assert d["dx"]>0 and d["n"]==z["n"] and np.isclose(d["blocks"],z["blocks"],rtol=.001)
        A=g.normal(0.,.4,(810,3));A[:,2]=1.
        P=g.normal(0.,.2,(145,3))+p
        j=int(g.integers(len(P)))
        P[j]=p
        d=A@p+g.normal(0.,.01,len(A))
        args=A,d,P,np.ones(len(A)),np.ones(len(A))*.15
        assert op.rank(*args)==j
        with patch.object(op,"native",return_value=None):assert op.rank(*args)==j
    assert maximum<.0003 and maximum2<.0003
    flat=np.zeros_like(a)
    for fn in (lambda:op.motion(flat,flat,flat.astype(bool)),lambda:op.phase(pair,cam,p,x[:5],y[:5]),
               lambda:op.phase(pair,cam,p,x[:-1],y)):
        try:fn()
        except ValueError:continue
        raise AssertionError("unconstrained registration")
    print("PASS 16 planes, 48 motion estimates and rejected degeneracies",maximum,maximum2,
          op.sha(op.DLL) if op.native() else "reference")


if __name__=="__main__":run()
