from test_rigid_kernels import np,cv2,centered,project_jacobian
from facet_tilt_v9 import project,standard,objective
from visible_faces_v9 import panels


def check():
    cam=(599.,606.,319.,238.,30.4,.23)
    t=.59
    n=np.array([.024,-np.cos(t),-np.sin(t)])
    n/=np.linalg.norm(n)
    ax=np.cross(n,[1.,0.,0.]);ax/=np.linalg.norm(ax)
    scene=n,588.,np.column_stack((ax,np.cross(n,ax))),cam
    center=np.r_[850.,20.]
    rng=np.random.default_rng(2192)
    for dx in (0.,.007,-.003):
        x=np.array([851.,19.,.5,140.,61.,40.,dx,-dx/2,.83])
        for eye in (0,1):
            fn=lambda z:project(z,center,scene,eye)
            v,j=fn(x)
            q,new=standard(x,center,scene)
            v1,polys=panels(q,*new,eye)
            np.testing.assert_allclose(v,v1,atol=1.e-8)
            np.testing.assert_allclose(j,centered(x,lambda z:fn(z)[0])[:,:,:8],atol=3.e-6,rtol=1.e-6)
            pts=rng.uniform(v.min(0)-4,v.max(0)+4,(240,2))
            args=dict(points=pts,polys=polys,offset=rng.normal(56.,15.,len(pts)),
                      radiance=[rng.normal(87.-i*16.,1.7,len(pts)) for i in range(len(polys))],
                      variance=[9.+i for i in range(len(polys))],desk_var=141.)
            f=lambda z:objective(args,z,center,scene,eye)
            approx=centered(x,lambda z:f(z)[0])
            np.testing.assert_allclose(f(x)[1].sum(0),approx,atol=1.e-3,rtol=2.e-5)
    print("PASS fixed footprint, two tilt derivatives, two views and nine-column photometric Jacobian")


if __name__=="__main__":check()
