"""Check the full shared panel photometric derivative, including nuisance variance terms."""
from test_rigid_kernels import np,cv2,centered,project_jacobian
from panel_pose_v9 import eye_terms,panels


def check():
    cam=(599.,606.,319.,238.,30.4,.23)
    t=.59
    n=np.array([.024,-np.cos(t),-np.sin(t)])
    n/=np.linalg.norm(n)
    ax=np.cross(n,[1.,0.,0.])
    ax/=np.linalg.norm(ax)
    scene=n,588.,np.column_stack((ax,np.cross(n,ax))),cam
    x=np.array([850.,20.,.5,140.,61.,40.,.83])
    rng=np.random.default_rng(2192)
    for eye in (0,1):
        uv,faces=panels(x[:6],*scene,eye)
        pts=rng.uniform(uv.min(0)-4,uv.max(0)+4,(520,2))
        args=dict(points=pts,polys=faces,offset=rng.normal(56.,15.,len(pts)),
                  radiance=[rng.normal(87.-i*16.,1.7,len(pts)) for i in range(len(faces))],
                  variance=[9.+i for i in range(len(faces))],desk_var=141.)
        def fn(v):return eye_terms(args,v[:6],v[6],scene,eye)
        cost,g,h=fn(x)
        assert np.linalg.eigvalsh(h).min()>0
        approx=centered(x,lambda v:fn(v)[0])
        np.testing.assert_allclose(g.sum(0),approx,atol=2.e-4,rtol=2.e-5)
    print("PASS panel integral, shape, blur and variance Jacobian in both cameras")


if __name__=="__main__":check()
