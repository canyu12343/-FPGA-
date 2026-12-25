"""Independent central differences for radiometry and the full pose Jacobian."""
from dev_cache import np,ctl
import outline_statistics_v9 as stat
from silhouette_v71 import project

def run():
    rng=np.random.default_rng(7355)
    alpha=rng.uniform(.01,.99,83)
    ids=rng.integers(0,len(alpha),(37,9))
    def cov():
        x=rng.normal(0.,5.,(37,9,9))
        return x@x.transpose(0,2,1)
    obs=dict(idx=ids,gap=83.,offset=rng.normal(50,26,size=ids.shape),noise=2.25*np.eye(9),
             foreground=cov(),background=cov())
    y,g=stat.likelihood(obs,alpha)
    cost,grad,I=stat.likelihood(obs,alpha,True)
    assert np.array_equal(y,cost) and np.linalg.eigvalsh(I).min()>0
    e=0.
    for i,unit in enumerate(np.eye(len(alpha))):
        def f(v):return stat.likelihood(obs,alpha+v*unit)[0].sum()
        diff=(f(1e-5)-f(-1e-5))/.00002
        e=max(e,abs(diff-g[i])/(1+abs(g[i])))
    assert e<1.e-6,e
    n=np.array([0.,-.8,-.6])
    b=1240.
    basis=np.column_stack((np.cross(n,[1.,0.,0.]),[1.,0.,0.]))
    assert np.allclose(np.cross(n,basis[:,0]),-basis[:,1])
    basis[:,1]*=-1
    q=np.array([1600.,1.,.35,85.,150.,80.])
    cam=(1172.,1172.,640.,360.,30.4,.2)
    im=np.clip(rng.normal(100,30,(720,1280)),0,255).astype('uint8')
    err=[]
    for eye in (0,1):
        uv=project(q,n,b,basis,cam,eye)
        image=im.copy()
        import cv2
        cv2.fillConvexPoly(image,cv2.convexHull(np.rint(uv).astype("i")),174)
        p=stat.prepare(image,uv)
        def objective(u):return stat.one_eye(p,u[:6],n,b,basis,cam,eye,u[6])
        u=np.r_[q,.76]
        val,g=objective(u)
        for i,unit in enumerate(np.eye(7)):
            step=1e-6 if i==2 else 1e-5
            d1=objective(u+step*unit)[0]
            d2=objective(u-step*unit)[0]
            d=(d1-d2)/(2*step)
            err.append(abs(g[i]-d)/(1+abs(d)))
    assert max(err)<.001,max(err)
    print("PASS 83 radiance coordinates and 14 pose/blur derivatives",e,max(err))

if __name__=="__main__":run()
