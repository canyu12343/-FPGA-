"""Independent tilted plane. Compare the separable sampling and gradients to the floating kernel."""
from test_desk_registration import np,cv2,geometry,patch,stereo
from distributed_desk_v9 import take,observe,plane


def check():
    cal=dict(fx=611.,fy=602.,cx=320.,cy=239.,d_cx=.18,baseline_mm=30.4)
    n=np.r_[.03,-.865,-.50];n/=np.linalg.norm(n)
    b=583.
    estimate=n+np.r_[.0005,.0001,.0012];estimate/=np.linalg.norm(estimate)
    q,seed=geometry(dict(plane_n=estimate,plane_d=b*1.001,center_table_mm=[890.,-40.],yaw_rad=.36,
                         dims_xy_mm=[144.,83.],H_mm=51.),cal)
    fx,fy,cx,cy,B,dcx=seed[-1]
    p=-n*(fx*B/b)
    v,u=np.indices((480,640))
    d=p[0]*(u-cx)/fx+p[1]*(v-cy)/fy+p[2]
    codes=np.rint((d+dcx)*64).astype("u2")
    c=np.full(codes.shape,2,"u1")
    rng=np.random.default_rng(814)
    def field(x,y):
        return 111.+31*np.cos(.37*x-.15*y)+23*np.sin(.28*y+.41*x)+29*np.cos(.81*x+.4*y)+7*np.sin(.93*y)
    dy=.114
    yr=v-dy
    xr=(u+dcx+p[2]-p[0]*cx/fx+p[1]*(yr-cy)/fy)/(1.-p[0]/fx)
    pair=tuple(np.rint(z+rng.normal(0.,.6,d.shape)).clip(0,255).astype("u1")
               for z in [field(u,v),1.025*field(xr,yr)+1.6])
    y=np.arange(81,417,4);x=np.arange(123,459,4)
    ray=np.column_stack(((x-cx)/fx,(y-cy)/fy,np.ones(len(x))))
    k=np.rint(ray@p+dcx).astype(int)
    addr=tuple((y*640+t)[:,None]+np.arange(-6,7) for t in (x,x-k))
    s=(ray@p+dcx-k-dy*.5*p[1]/fy)/(2.-p[0]/fx)
    z=np.r_[p,dy]
    a,j=take(pair[0],addr[0],s,-.5*dy)[:2]
    l,r,jl,jr=stereo((patch(pair[0],y,x),patch(pair[1],y,x-k)),ray,k,seed[-1],z)
    np.testing.assert_allclose(a,l,atol=7.e-5)
    np.testing.assert_allclose(j,jl[:,2]*(2.-p[0]/fx),atol=.008)
    new,proof=plane(pair,codes,c,q,seed,.04)
    assert abs(proof["shift_y_px"]-dy)<.005 and proof["samples"]>10000
    assert abs(new[1]-b)<.25 and np.linalg.norm(new[0]-n)<.0005
    print("PASS dense support, full-precision interpolation, common vertical residual",proof)
    for pair0,cnf in ((pair,c|16),((pair[0]*0,pair[1]),c)):
        try:plane(pair0,codes,cnf,q,seed,.04)
        except ValueError:pass
        else:raise AssertionError("unsupported registration")


if __name__=="__main__":
    cv2.setNumThreads(1)
    check()

