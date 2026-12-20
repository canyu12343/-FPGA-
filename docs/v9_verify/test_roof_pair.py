"""Independent pinhole scene with an observed affine disparity plane, no table specifications in solver."""
from test_desk_registration import np,cv2,geometry
from roof_pair_v9 import estimate


def tilted():
    cam=dict(fx=586.,fy=590.,cx=319.75,cy=240.25,baseline_mm=30.4,d_cx=.1875)
    n=np.array([.017,-.85,-.53]);n/=np.linalg.norm(n)
    b=556.
    q,scene=geometry(dict(plane_n=n,plane_d=b,center_table_mm=[846.,10.],yaw_rad=.6,
                         dims_xy_mm=[135.,78.],H_mm=65.),cam)
    fx,fy,cx,cy,B,dcx=scene[-1]
    truth=67.
    v,u=np.indices((480,640))
    p=-n*fx*B/(b-truth)
    d=p[0]*(u-cx)/fx+p[1]*(v-cy)/fy+p[2]
    rng=np.random.default_rng(47561)
    codes=np.rint((d+dcx+rng.normal(0.,.02,d.shape))*64).astype("u2")
    c=np.full(codes.shape,2,"u1")
    def field(x,y):
        return 115.+40*np.cos(.37*x-.15*y)+23*np.sin(.28*y+.41*x)+29*np.cos(.81*x+.4*y)+7*np.sin(.93*y)
    for delta in (-.22,.13):
        yr=v-delta
        xr=(u+dcx+p[2]-p[0]*cx/fx+p[1]*(yr-cy)/fy)/(1.-p[0]/fx)
        L,R=[np.rint(z+rng.normal(0.,.7,d.shape)).clip(0,255).astype("u1")
             for z in [field(u,v),1.04*field(xr,yr)+3]]
        desk=dict(sigma_px=.001,shift_y_px=delta)
        fit=estimate((L,R),codes,c,q,scene,.05,desk)
        assert abs(fit["height_mm"]-truth)<.12 and fit["sigma_mm"]>0,fit
        print("height",truth,round(fit["height_mm"],4),round(fit["sigma_mm"],4),fit["samples"])
    for a,s,j,e in (((L,R),codes,c|16,desk),((L,R),codes,c*0,desk),((L*0,R*0),codes,c,desk),
                    ((L,R),codes,c,dict(desk,shift_y_px=1.)),((L,np.roll(R,13,axis=1)),codes,c,desk),
                    ((L,R),np.rint((d*(b-truth)/b+dcx)*64).astype("u2"),c,desk)):
        try:estimate(a,s,j,q,scene,.05,e)
        except ValueError:pass
        else:raise AssertionError("unsafe height evidence")
    print("PASS measured roof, two vertical offsets, exposure gain, absent, filled, flat and unrelated evidence")


if __name__=="__main__":
    cv2.setNumThreads(1)
    tilted()
