"""Numerical tests of the production optical model. No image archive required."""
import numpy as np
import dev_control
from contour_psf_v9 import ndtr,pixel_terms,uncertainty,separations,prepare_eye,vertex_grad,project
from desk_contrast_v9 import register,changed_region
from observed_cuboid_v9 import measure
from psf_probe import gradient_check
import cv2


def rejects(func,label):
    try:func()
    except ValueError as exc:
        assert label in str(exc),(label,str(exc))
    else:raise AssertionError("accepted "+label)


def integrated_rectangle():
    rng=np.random.default_rng(1428)
    worst=0.
    for i in range(32):
        half=rng.uniform(1.5,45.,size=2)
        rot=rng.uniform(-np.pi,np.pi)
        a,b=np.cos(rot),np.sin(rot)
        R=np.array([[a,-b],[b,a]])
        uv=np.array([[-1.,-1.],[1.,-1.],[1.,1.],[-1.,1.]])*half
        s=rng.uniform(.53,1.6)
        p=rng.uniform(-half-5,half+5,size=(400,2))
        p=np.concatenate([p,uv,np.array([[half[0],0.],[0.,-half[1]]])])
        oracle=(ndtr((half-p)/s)-ndtr((-half-p)/s)).prod(axis=1)
        val=pixel_terms(p@R,uv@R,s)[0]
        worst=max(worst,float(abs(oracle-val).max()))
    assert worst<5.e-11,worst
    print(f"PASS integrated blur 12992 rays, worst absolute error {worst:.2g}")


def alignment_checks():
    rng=np.random.default_rng(9187)
    ref=cv2.GaussianBlur(rng.integers(50,205,(480,640),dtype="uint8"),(5,5),.85)
    current=np.rint(1.055*ref+3).astype("uint8")
    mask=np.ones_like(ref,dtype=bool)
    im=current.copy()
    im[210:260,290:370]=215
    model,stats=register(im,ref,mask)
    assert stats["motion_px"]<.02 and .99<stats["gain"]<1.10 and np.median(abs(model-current))<.6
    rejects(lambda:register(np.roll(im,2,axis=1),ref,mask),"reference")
    rejects(lambda:register(255-im,ref,mask),"reference")
    rejects(lambda:register(im,ref[:120],mask),"format")
    rejects(lambda:register(im,ref,mask&False),"overlap")
    d=np.full_like(ref,18.,dtype=float)
    plane=dict(mask=mask,desk=d.copy())
    depth=d.copy()
    depth[210:260,290:370]+=1.
    shifted=np.roll(current,-19,axis=1)
    right=shifted.copy()
    right[210:260,271:351]=215
    refpair=(ref,np.roll(ref,-19,axis=1))
    rejects(lambda:changed_region((current,shifted),refpair,plane,depth,mask,0.,.05),"no_changed_depth")
    rejects(lambda:changed_region((im,shifted),refpair,plane,depth,mask,0.,.05),"no_supported_change")
    region,_,_,info=changed_region((im,right),refpair,plane,depth,mask,0.,.05)
    assert info["votes"]>3900 and (region&(depth>d)).sum()>3900 and region.sum()<4500
    rejects(lambda:changed_region((im,right),refpair,plane,d,mask,0.,.05),"no_changed_depth")
    kwargs=dict(fx=585.,fy=585.,cx=320.,cy=240.,baseline_mm=30.4)
    q=np.full((480,640),1024,"uint16")
    rejects(lambda:measure(im,right,q,prior=np.zeros(3),**kwargs),"invalid_plane_prior")
    rejects(lambda:measure(im,right,q,prior=[1,1,float("nan")],**kwargs),"invalid_plane_prior")
    rejects(lambda:measure(im,right,q.astype("float32"),**kwargs),"expected_U8")
    rejects(lambda:measure(im,right,q,conf_u8=q,**kwargs),"confidence_format")
    print("PASS stationary reference, moved eye, changed-only, unsupported depth and malformed data")


def sensitivity_check():
    n=np.array([0.,-.8,-.6])
    basis=np.array([[0.,-1.],[-.6,0.],[.8,0.]])
    q=np.array([1600.,0.,.69,136.,90.,40.])
    b=1220.
    cam=(1172.,1172.,640.,360.,30.4,.25)
    img=np.zeros((720,1280),np.uint8)
    ref=np.zeros_like(img,dtype=float)
    params=[]
    for eye in (0,1):
        uv,j=vertex_grad(q,n,b,basis,cam,eye)
        assert j.shape==(8,2,6)
        assert np.all(separations(uv)>0.)
        img.fill(50)
        cv2.fillConvexPoly(img,cv2.convexHull(np.rint(uv).astype("i")),160)
        ref.fill(50.)
        params.append(prepare_eye(img,ref,1.,uv))
    a=np.array(uncertainty(params,q,n,b,basis,cam,.86))
    b2=np.array(uncertainty(params,q,n,b,basis,cam,.86,.025))
    assert np.isfinite(a).all() and np.all(a>0) and np.all(b2<=a+1.e-10)
    print("PASS binocular sensitivity and independent height information")


if __name__=="__main__":
    integrated_rectangle()
    gradient_check()
    sensitivity_check()
    alignment_checks()
