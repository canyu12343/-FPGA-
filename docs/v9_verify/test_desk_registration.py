"""Analytic, textured inclined support. Independent inverse warp. No external images."""
from test_rigid_kernels import centered,project_jacobian,np,cv2
from desk_registration_v9 import patch,stereo,register,transport
from edge_bundle_v9 import geometry


def table():
    cam=dict(fx=586.,fy=590.,cx=319.75,cy=240.25,baseline_mm=30.4,d_cx=.1875)
    n=np.array([.017,-.85,-.53])
    n/=np.linalg.norm(n)
    b=556.
    wrong=n+np.array([.0008,-.002,.002])
    wrong/=np.linalg.norm(wrong)
    q,scene=geometry(dict(plane_n=wrong,plane_d=b*1.003,center_table_mm=[846.,10.],yaw_rad=.6,
                         dims_xy_mm=[135.,78.],H_mm=65.),cam)
    fx,fy,cx,cy,B,dcx=scene[-1]
    p=-n*fx*B/b
    v,u=np.indices((480,640))
    desk=p[0]*(u-cx)/fx+p[1]*(v-cy)/fy+p[2]
    d=np.rint((desk+dcx)*64).astype("u2")
    c=np.full(d.shape,2,"u1")
    rng=np.random.default_rng(1571)
    # Composite of bandlimited oblique gratings, sampled independently in the two eyes.
    def field(x,y):
        return 115.+40*np.cos(.37*x-.15*y)+23*np.sin(.28*y+.41*x)+29*np.cos(.81*x+.4*y)+7*np.sin(.93*y)
    delta=-.17
    yr=v-delta
    xr=(u+dcx+p[2]-p[0]*cx/fx+p[1]*(yr-cy)/fy)/(1.-p[0]/fx)
    obs=[field(u,v),1.04*field(xr,yr)+3]
    L,R=[np.rint(z+rng.normal(0,.4,d.shape)).clip(0,255).astype("u1") for z in obs]
    iy=np.arange(63,383,5)
    ix=np.arange(113,433,5)
    rays=np.column_stack(((ix-cx)/fx,(iy-cy)/fy,np.ones(len(ix))))
    k=np.rint(rays@p+dcx).astype(int)
    tiles=patch(L,iy,ix),patch(R,iy,ix-k)
    def fn(z):
        a,b,_,_=stereo(tiles,rays,k,scene[-1],z)
        return np.r_[a,b]
    z=np.r_[p,delta]
    _,_,ja,jb=stereo(tiles,rays,k,scene[-1],z)
    np.testing.assert_allclose(centered(z,fn),np.vstack((ja,jb)),rtol=2.e-5,atol=2.e-6)
    new,report=register((L,R),d,c,scene,q,.04)
    assert abs(report["shift_y_px"]-delta)<.01
    assert np.linalg.norm(n-new[0])<.001 and abs(new[1]-b)<.5,(new[:2],report)
    q1=transport(q,scene,new)
    # Base center stays on the same left-eye ray.
    def base(a,q):
        w=a[2]@q[:2]-a[0]*a[1]
        return w/w[2]
    np.testing.assert_allclose(base(scene,q),base(new,q1),atol=1.e-10)
    for pair,conf in (((L,R),c|16),((L,R),c*0),((L*0,R*0),c),((L,np.roll(R,4,axis=0)),c)):
        try:register(pair,d,conf,scene,q,.04)
        except ValueError:pass
        else:raise AssertionError("unobservable alignment")
    print("PASS 4 analytic warp derivatives, tilted support, signed line residual, gain, no texture, fill and occlusion",report)


if __name__=="__main__":
    cv2.setNumThreads(1)
    table()
