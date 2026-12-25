"""Independent numerical tests for visibility, photometry, and inverse-depth planes."""
from dev_cache import np,ctl
import visible_faces_v9 as face
from observed_cuboid_v9 import entrance
from contour_psf_v9 import pixel_terms
import cv2

def run():
    rng=np.random.default_rng(14193)
    cam=(1172.,1145.,640.,360.,30.4,.1875)
    n=np.array([0.,-.8,-.6])
    b=1240.
    x=np.cross(n,[1.,0.,0.])
    basis=np.column_stack((x,np.cross(n,x)))
    worst=[0.,0.,0.]
    seed=0
    for t in [.35,1.81,-1.21,-.006]:
        q=np.array([1600.,1.,t,85.,150.,80.])
        for eye in (0,1):
            uv,polys=face.panels(q,n,b,basis,cam,eye)
            hull=cv2.convexHull(uv.astype('f'),returnPoints=False).ravel()
            area=lambda p:cv2.contourArea(uv[p].astype("f"),oriented=True)
            assert min(map(area,polys))>0 and abs(sum(map(area,polys))-area(hull))<1e-6
            image=np.clip(rng.normal(100,20,(720,1280)),0,255).astype("uint8")
            for k,p in enumerate(polys):cv2.fillConvexPoly(image,np.rint(uv[p]*16).astype("i"),196-k*19,shift=4)
            z=face.prepare(image,q,n,b,basis,cam,eye)
            pts=z["points"][::3]
            a=pixel_terms(pts,uv[hull],.89)[0]
            shares=sum(pixel_terms(pts,uv[p],.89)[0] for p in polys)
            worst[0]=max(worst[0],np.max(abs(shares-a)))
            def f(v):return face.eye_cost(z,v[:6],n,b,basis,cam,eye,v[6])
            u=np.r_[q,.76]
            val,g=f(u)
            for i,unit in enumerate(np.eye(7)):
                step=1e-6 if i==2 else 1e-5
                numeric=(f(u+step*unit)[0]-f(u-step*unit)[0])/(2*step)
                worst[1]=max(worst[1],abs(numeric-g[i])/(1+abs(numeric)))
            seed+=1
        ray=np.c_[rng.uniform(-.053,.053,512),rng.uniform(-.03,.03,512),np.ones(512)]
        fb=cam[0]*cam[4]
        pred,jac=face.entrance_jac(q,ray,fb,basis,n,b)
        def h(q):return entrance(q,ray,fb,basis,n,b)
        assert np.allclose(pred,h(q))
        for i,unit in enumerate(np.eye(6)):
            step=1.e-7 if i==2 else 1e-5
            numeric=(h(q+step*unit)-h(q-step*unit))/(2*step)
            worst[2]=max(worst[2],max(abs(numeric-jac[:,i])/(1+abs(numeric))))
    assert worst[0]<1.e-7 and worst[1]<.001 and worst[2]<.00005,worst
    print("PASS",seed,"eye projections, area partition, 56 image and 12288 disparity derivatives",worst)

if __name__=="__main__":run()
