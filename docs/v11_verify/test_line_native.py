"""Cross-check native likelihood with the pre-existing independent NumPy implementation."""
from dev_pixels import require,np,cv2
from geometry_v11 import line_fit as lf
from geometry_v10 import profiled_panels as pl

def fixture():
    rng=np.random.default_rng(6603)
    for tilt in [17.,31.]:
        t=np.deg2rad(tilt)
        n=np.array([0.,-np.cos(t),-np.sin(t)])
        a=np.cross(n,[1.,0.,0.]);a/=np.linalg.norm(a)
        basis=np.column_stack((a,np.cross(n,a)))
        for z in (730.,2050.):
            sc=n,z*np.sin(t),basis,(604.,604.,317.,239.,30.7,.08)
            for yaw in (0.,-.52,.24):
                p=np.array([z*np.cos(t),0.,yaw,142.,109.,67.])
                for i in (0,1):
                    uv,faces=pl.panels(p,*sc,i)
                    im=np.full((480,640),80,"u1")
                    for j,face in enumerate(faces):
                        cv2.fillConvexPoly(im,np.rint(uv[face]*16.).astype("i"),170-21*j,shift=4)
                    v=cv2.GaussianBlur(im,(0,0),1.1).astype(float)+rng.normal(0,1.7,im.shape)
                    yield np.rint(v).clip(0,255).astype("u1"),p,sc,i


def check():
    require(lf.native.attach() and lf.area.attach(),"kernels")
    cv2.setNumThreads(1)
    errors=np.zeros((2,5))
    seen=set()
    def difference(a,b):
        return [np.linalg.norm(np.asarray(a[k])-b[k])/max(1.,np.linalg.norm(a[k]))
                for k in ("value","grad","info","cluster","levels")]
    for im,p,sc,i in fixture():
        o=lf.design(im,p,sc,i,-.14)
        nf=len(o["faces"])
        seen.add(nf)
        v=np.r_[p,1.08]
        ref=pl.eye_term(o,v,sc,i)
        X,D,_=pl.assemble(o,v,sc,i)
        precise=lf.native.normal(o,X[:,:nf],D,o["inputs"])
        fast=lf.system(o,v,sc,i)
        errors=np.maximum(errors,[difference(ref,y) for y in (precise,fast)])
        require(ref["seams"]==fast["seams"] and ref["lines"]==fast["lines"],"wrong counts")
    print("likelihood deviations",errors,seen,flush=True)
    require(seen=={2,3} and np.max(errors[0])<1.e-7,"Schur deviation")
    require((errors[1]<[.0001,.006,.003,.007,.0002]).all(),"panel deviation")
    test=list(o["inputs"])
    for idx in range(len(test)):
        bad=test.copy()
        a=test[idx].copy()
        a.flat[0]=-2 if a.dtype.kind=="i" else np.inf
        bad[idx]=a
        try:lf.native.normal(o,X[:,:nf],D,bad)
        except ValueError:pass
        else:raise AssertionError("accepted malformed "+str(idx))
    for f in (0.,-1.,np.nan,1.e9):
        bad=test.copy()
        bad[6]=np.full_like(bad[6],f)
        try:lf.native.normal(o,X[:,:nf],D,bad)
        except ValueError:pass
        else:raise AssertionError("invalid prior")
    print("PASS line numerics and invalid inputs")


if __name__=="__main__":check()
