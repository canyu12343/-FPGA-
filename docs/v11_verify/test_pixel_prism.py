"""A derivative check and an isolated, known-pose perturbation test.

Rendering and analytic depth in this file are for unit tests alone.
No real photos or dimensions are consumed. Production trials never pass a
reference pose to the estimator.
"""
from types import SimpleNamespace
from dev_pixels import np,cv2,require
from geometry_v11 import field_corner
from geometry_v11.joint import lines
import handling_rig as rig
import pixel_prism as optics


def derivative():
    rng=np.random.default_rng(73668)
    high=0.
    for j in (0,3,6,7):
        spec=rig.world(j)
        v=spec["position"]+lines.COEFFICIENTS@spec["axes"]
        faces=optics.regions(v,rig.CAM)
        for k,uv in enumerate(lines.projection(v,rig.CAM)):
            pts,level,basis=optics.sample(np.zeros((480,640)),uv,faces,500)
            coef=rng.uniform(20.,210.,size=len(faces)+basis.shape[1])
            fractions,deriv=optics.cover(pts,uv,faces,1.1)
            J=optics.sensitivity(faces,deriv,basis,coef)
            def draw(u):
                f,_=optics.cover(pts,u,faces,1.1,False)
                return optics.shading(f,basis)@coef
            m=rng.standard_normal(uv.shape)
            h=1.e-5
            measured=(draw(uv+h*m)-draw(uv-h*m))/(2*h)
            error=np.linalg.norm(measured-J@m.ravel())/np.linalg.norm(measured)
            high=max(high,error)
            require(error<1.e-6,"bad radiance derivative")
    print("PASS 8 views max gradient error",high,flush=True)


def fixture(j):
    spec=rig.world(j)
    eyes=rig.sequence(j,0)[0]
    c=field_corner.Chart((spec["up"],spec["high"]),rig.CAM)
    v=spec["position"]+lines.COEFFICIENTS@spec["axes"]
    v0=optics.Pose(c,v)
    noise=np.array([.9,-.69,.45,-.06,.1,.04,1.15,-1.24,1.47,0.])
    seed=v0.eval(noise)[0]
    y,x=np.indices((480,640))
    axis=spec["axes"]
    ray=np.stack(((x-rig.CAM["cx"])/rig.CAM["fx"],(y-rig.CAM["cy"])/rig.CAM["fy"],
                  np.ones_like(x)),axis=2)
    inv=axis.T/(axis**2).sum(1)
    t=ray@inv
    a=spec["position"]@inv
    with np.errstate(divide="ignore"):
        d1=a/t
        d2=(1.+a)/t
    z=np.minimum(d1,d2).max(2)
    good=(np.maximum(d1,d2).min(2)>z)&(z>1.)
    q=np.zeros((480,640),"u2")
    q[good]=np.rint(c.F*c.B/z[good]*64.).astype("u2")
    ev=SimpleNamespace(eyes=[np.ascontiguousarray(eyes[:,:,k]) for k in (0,1)],observed=(q,good))
    return c,ev,v,seed


def run():
    cv2.setNumThreads(1)
    derivative()
    err=[]
    for j in range(8):
        c,ev,v,seed=fixture(j)
        update=optics.Objective(c,ev,seed,limit=2800)
        fitted,note=update.solution()
        truth=lines.projection(v,c.cam)
        def diff(points):
            residual=lines.projection(points,c.cam)-truth
            return float(np.sqrt(np.mean(residual**2)))
        pair=[diff(seed),diff(np.array(fitted["corners"]))]
        err.append(pair)
        print(j,np.round(pair,4),note["steps"],note["footprint"],flush=True)
    a,b=np.asarray(err).T
    require((a>b).sum()>=7 and np.median(b)<.60*np.median(a),"optical mismatch")
    print("PASS pixel reprojection RMS median",np.median(a),np.median(b))


if __name__=="__main__":
    run()
