"""Independent pinhole / Gaussian half-plane checks for the fast fixed desk path."""
from dev_pixels import np,cv2,require
from scipy.special import ndtr
from geometry_v11 import optical_native as native,silhouette,direct_box as direct
from test_bench import cam,shape


def analytic():
    rng=np.random.default_rng(1105)
    n=480
    s=rng.uniform(-2.6,2.6,n)
    t=rng.uniform(-.5,.5,(n,1))+np.arange(-6.,7.)
    t*=rng.choice([-1.,1.],(n,1))
    m=np.where(np.arange(n)%2==1,170.,83.)[:,None]
    base=255.-m
    slope=rng.uniform(-1.75,1.75,(n,1))
    for blur in (.65,.95,1.25):
        z=(t-s[:,None])/blur
        phi=np.exp(-.5*z*z)/np.sqrt(2.*np.pi)
        desk=base+slope*t
        value=desk+(m-desk)*ndtr(z)-blur*phi*slope
        lines=np.stack((t,value,desk,slope+np.zeros_like(t)),axis=2)
        d=native.estimate(lines,blur,2.,0.)
        err=abs(d[:,0]-s)
        print("analytic",blur,float(np.median(err)),float(err.max()))
        require((d[:,1]>0).all() and err.max()<.02,"subpixel detector")
        lines[:,:,1]=desk
        e=native.estimate(lines,blur,2.,0.)
        require(not np.any((e[:,1]>0)&(abs(e[:,2])>8)),"uniform edge")
    try:native.estimate(np.full_like(lines,np.nan),1.,3.,0.)
    except ValueError:pass
    else:raise AssertionError("nonfinite input")


def derivative():
    box=shape(31.)
    frame=direct.Frame(box,cam)
    base=np.zeros(6)
    state=frame.project(base)
    for eye,uv in enumerate(state["uv"]):
        c=silhouette.contour(uv)
        a,b=c.T
        pts=uv[a]*.65+uv[b]*.35+[.7,-.85]
        observation=(pts,c,np.ones(len(c)),np.arange(len(c)))
        J=silhouette.equation(observation,uv,state["d"][eye])[0]
        def err(p):
            u=frame.project(p)["uv"][eye]
            return silhouette.equation(observation,u,state["d"][eye])[1]
        h=1.e-4
        num=np.stack([(err(-d*h)-err(d*h))/(2*h) for d in np.eye(6)],axis=1)
        require(np.max(abs(J-num))<.00001,"projection derivative")
    print("PASS both-eye normal Jacobians, all six coordinates")


if __name__=="__main__":
    require(native.attach(),"build optical_native.py first")
    analytic()
    derivative()
