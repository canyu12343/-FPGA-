"""Independent nuisance elimination and finite-difference checks on generated arrays."""
from test_rigid_kernels import centered,project_jacobian,cv2,np
from edge_bundle_v9 import coverage,solve_lights,geometry,edge_pixels


def test():
    rng=np.random.default_rng(1753)
    a=rng.uniform(size=173)
    g=rng.integers(0,9,len(a))
    w=rng.uniform(.2,1,len(a))
    hint=rng.uniform(80,201,(9,2))
    values=rng.uniform(0,255,len(a))
    levels,inv=solve_lights(a,values,g,hint,w,2.)
    for i in range(9):
        k=g==i
        design=np.column_stack((1.-a[k],a[k]))
        v=values[k]
        T=np.vstack((design*np.sqrt(w[k,None]),np.sqrt(2.)*np.eye(2)))
        r=np.r_[v*np.sqrt(w[k]),hint[i]*np.sqrt(2.)]
        np.testing.assert_allclose(levels[i],np.linalg.lstsq(T,r,rcond=None)[0],atol=1.e-9)
        np.testing.assert_allclose(inv[i]@(T.T@T),np.eye(2),atol=1.e-10)
    cam=dict(fx=601.,fy=606.,cx=323.,cy=232.,baseline_mm=30.4,d_cx=.32)
    m=dict(plane_n=[0.,-.8,-.6],plane_d=645.,center_table_mm=[800.,0.],yaw_rad=.37,dims_xy_mm=[149.,68.],H_mm=90.)
    q,par=geometry(m,cam)
    for eye in (0,1):
        uv,j=project_jacobian(q,*par,eye)
        hull=cv2.convexHull(uv.astype("f"),returnPoints=False).ravel()
        p=rng.normal(0.,1.1,(112,2))+uv[rng.choice(hull,112)]
        def fn(input):
            a,b=project_jacobian(input[:6],*par,eye)
            return coverage(p,a[hull],b[hull],input[6])[0]
        v,grad=coverage(p,uv[hull],j[hull],.78)
        np.testing.assert_allclose(grad,centered(np.r_[q,.78],fn),rtol=3.e-5,atol=3.e-6)
        try:edge_pixels(np.full((480,640),122,"u1"),uv)
        except ValueError as ex:assert str(ex)=="low_contrast"
        else:raise AssertionError("silent contour made from constant raster")
    print("PASS analytic edge motion in both cameras, nine local lighting solves, flat input rejected")


if __name__=="__main__":test()
