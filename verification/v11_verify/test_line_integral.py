"""Direct checks on subpixel ridges, paired line normals and empty responses."""
from dev_pixels import np,cv2,require
from geometry_v11.joint import lines
from geometry_v11.optics import projective as pg
from geometry_v11 import measure
from test_seam import draw,CAM,world
import line_integral as li


def direct():
    ends=np.array([[-1.4,1.5],[1.4,1.55],[-1.,.25],[0.,0.],[.37,-.42]])
    limits=[]
    for n in (7,9,12):
        span=li.ST*np.arange(-n,n+1)
        loc=ends[:,0,None]*(1-li.FRACTION)+ends[:,1,None]*li.FRACTION
        response=np.exp(-.5*((span-loc[:,:,None])/.72)**2)
        targets,_,_,ok=li.velocity(response.astype("f"),n)
        require(ok.all(),"missed line")
        limits.append(abs(targets-ends).max())
        for bad in (np.zeros_like(response),np.ones_like(response)*.035):
            require(not li.velocity(bad.astype("f"),n)[-1].any(),"flat input")
    require(max(limits)<.27,"localization")
    print("maximum endpoint residual",np.round(limits,4))


def paired():
    counts=[]
    errors=[]
    for i in range(8):
        w=world(i)
        v=lines.COEFFICIENTS@w["axes"]+w["position"]
        shape=pg.Pose.read(v,CAM)
        p=draw(v)
        result=li.integrals(p,v,CAM,9)
        obs=li.anchors(result)
        residual=obs.distance(lines.projection(v,CAM))
        counts.append(len(obs.edges)//2)
        errors.append(np.median(abs(residual)))
        points,jac,_=shape.differential()
        uv,j=pg.optical(CAM,points,jac)
        e,der=pg.strokes(obs,uv,j)
        require(np.max(abs(e-residual))<1.e-7,"normal")
        for k,d in enumerate(np.eye(9)):
            eps=1.e-6
            updated=shape.step(d*eps)
            difference=(obs.distance(lines.projection(updated.points(),CAM))-residual)/eps
            require(abs(der[:,:,k]-difference).max()<.002,"jacobian")
        bad=li.integrals((p[0],np.zeros_like(p[0])),v,CAM)
        try:li.anchors(bad)
        except measure.NUMERIC:pass
        else:raise AssertionError("monocular edge")
    print("paired",counts,"median normal residual",np.round(errors,3))
    require(min(counts)>=4 and max(errors)<.51,"profiles")


if __name__=="__main__":
    cv2.setNumThreads(1)
    direct()
    paired()
    print("PASS line integrals")
