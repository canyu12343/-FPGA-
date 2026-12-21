"""Independent analytic edges, projection and plane Jacobians; no reference sizes in runtime."""
from dev_pixels import np,cv2,require
from geometry_v11 import in_frame_fit as fit, direct_box as direct, measure as m,table_native
from scipy.special import ndtr
from test_bench import cam,shape


def halfplanes():
    rng=np.random.default_rng(5971)
    s=rng.uniform(-2.8,2.8,(660,1))
    contrast=rng.choice([-91.,91.],len(s))[:,None]
    for sigma in (.65,1.,1.5,2.):
        pix=120.+contrast*ndtr((fit.SAMPLES[None]-s)/sigma)
        shift,good,var,_,_=fit.transition(pix)
        err=np.abs(shift-s[:,0])
        print(sigma,int(good.sum()),round(err.max(),6))
        require(good.all() and err.max()<.035 and np.isfinite(var).all(),"half plane")
    require(not fit.transition(np.full_like(pix,81.))[1].any(),"imaginary edges")


def fixture():
    a=shape(28.)
    pts=np.asarray(a["corners"])
    centered=pts-pts.mean(0)
    projected=centered@cv2.Rodrigues(np.array([-.38,.10,.05]))[0].T+pts.mean(0)
    frame=direct.Frame(m.geometry(a["dims"],projected,cam),cam)
    return frame


def differential():
    frame=fixture()
    src=frame.project(np.zeros(6))
    free=fit.Free(frame,src)
    cur=free.project()
    require(np.max(abs(cur["uv"]-src["uv"]))<1.e-8,"body initialization")
    q=np.full((480,640),1610,np.uint16)
    data=(None,None,q,np.full_like(q,2,dtype="u1"))
    rays=fit.rays(data,cur,frame)
    J,r=fit.residual(cur,frame,rays)
    h=1.e-4
    def evaluate(d):
        v=fit.Free(frame,src)
        v.apply(d)
        x=v.project()
        return x["uv"],fit.residual(x,frame,rays)[1]
    for i,d in enumerate(np.eye(9)):
        u,g=evaluate(h*d)
        v,w=evaluate(-h*d)
        require(abs((u-v)/2./h-cur["d"][:,:,:,i]).max()<1.e-6,"body derivative")
        require(abs((w-g)/2./h-J[:,i]).max()<1.e-6,"depth derivative")
    print("PASS both eyes, 9 coordinates, fixed disparity rays",len(r))


def losses():
    frame=fixture()
    q=np.zeros((480,640),np.uint16)
    eye=np.full(q.shape,128,np.uint8)
    data=eye,eye,q,eye
    for route in ("table","table_depth","body"):
        try:fit.fit(data,frame,np.zeros(6),route)
        except m.NUMERIC:pass
        else:raise AssertionError("no optical evidence")
    try:fit.fit(data,frame,np.ones(6),"body")
    except ValueError:pass
    else:raise AssertionError("shape prior")
    print("PASS flat field, invalid initialization")


if __name__=="__main__":
    require(table_native.attach(),"missing depth verifier")
    halfplanes()
    differential()
    losses()
