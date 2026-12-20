"""Development. Estimate a measured support from more spatial cells without resampling the FPGA depth.

Use symmetric stereo image shifts with precomputed horizontal interpolation
weights and one streaming vertical filter per camera. The solver has three
affine disparity parameters and one common vertical residual. Cache contents
are trigonometric interpolation weights, never frame data.
"""
from functools import lru_cache
import numpy as np
import cv2
from desk_registration_v9 import sites,kernel
from rigid_kernels_v9 import project_jacobian
from plane_model_v7 import mad


@lru_cache(maxsize=1)
def table():
    w,dw=kernel(np.arange(-6144,6145)/4096.,6)
    w.flags.writeable=False
    dw.flags.writeable=False
    return w,dw


def vertical(im,shift):
    w,g=kernel(float(shift),4)
    return tuple(cv2.filter2D(im,cv2.CV_32F,k.astype("f")[:,None]) for k in (w,g))


def take(im,addr,dx,dy):
    if np.max(np.abs(dx))>1.49:raise ValueError("warp_bound")
    w,g=table()
    ht,vt=vertical(im,dy)
    ind=np.rint(dx*4096.).astype(int)+6144
    t=w[ind]
    # First-order correction across each 1/4096 pixel table interval.
    a=ht.ravel()[addr]
    dot=lambda m,n:np.einsum("ij,ij->i",m,n)
    gx=dot(a,g[ind])
    return dot(a,t)+gx*(dx-(ind-6144)/4096.),gx,dot(vt.ravel()[addr],t)


def observe(images,addresses,rays,k,cam,z):
    fx,fy,_,_,_,dcx=cam
    p=z[:3];v=z[3]
    den=2.-p[0]/fx
    if den<1 or abs(v)>.65:raise ValueError("warp_outside")
    s=(rays@p+dcx-k-.5*v*p[1]/fy)/den
    l,lx,ly=take(images[0],addresses[0],s,-v*.5)
    r,rx,ry=take(images[1],addresses[1],-s,v*.5)
    if min(l.std(),r.std())<3.:raise ValueError("no_support_texture")
    gain=float(np.clip(l.std()/r.std(),.65,1.55))
    residual=l-gain*r
    residual-=np.median(residual)
    sig=max(.8,float(mad(residual)))
    weight=1./(1.+(residual/(2.5*sig))**2)
    moved=rays.copy()
    moved[:,0]+=s/fx
    moved[:,1]-=.5*v/fy
    j=np.column_stack((moved,np.full(len(l),-.5*p[1]/fy)))*((lx+gain*rx)/den)[:,None]
    j[:,3]-=.5*(ly+gain*ry)
    F=np.column_stack((j,np.ones(len(l)),r-r.mean()))
    info=F.T@(F*weight[:,None])
    if np.linalg.cond(info)>1.e7:raise ValueError("unstable_desk")
    inv=np.linalg.inv(info)
    score=F*(weight*residual)[:,None]
    delta=-(inv@score.sum(axis=0))[:4]
    return delta,score,inv,sig,float(np.corrcoef(l,r)[0,1])


def plane(images,q6,conf,q,scene,noise):
    n,b,basis,cam=scene
    fx,fy,cx,cy,B,dcx=cam
    fb=fx*B
    old=-n*fb/b
    poly=project_jacobian(q,*scene,0)[0]
    # Temporal and stereo overlap are facts of the camera stream. Even adjacent
    # valid pixels do not count as independent samples in the spatial uncertainty.
    y,x,rays,k,groups,measured=sites(q6,conf,cam,old,noise,poly,nmax=24576)
    width=q6.shape[1]
    if min((x-k).min(),x.min())<6 or max((x-k).max(),x.max())>=width-6:
        raise ValueError("outside_image")
    addr=tuple((y*width+u)[:,None]+np.arange(-6,7) for u in (x,x-k))
    start=rays@old
    tol=np.maximum(.025*start,max(.12,5.*noise))
    z=np.r_[old,0.]
    for i in range(10):
        step,score,inv,sig,corr=observe(images,addr,rays,k,cam,z)
        if not np.isfinite(step).all():raise ValueError("nonfinite_support")
        if np.max(abs(rays@step[:3]))<.0001 and abs(step[3])<.0001:break
        z+=step
        if np.max(abs(rays@z[:3]-start)/tol)>1 or abs(z[3])>.65:raise ValueError("support_disagreement")
    else:raise ValueError("unsettled_support")
    if not np.isfinite(corr) or corr<.75:raise ValueError("unreliable_alignment")
    p=z[:3]
    n1=-p/np.linalg.norm(p)
    b1=fb/np.linalg.norm(p)
    tilt=np.degrees(np.arccos(np.clip(n@n1,-1.,1.)))
    if tilt>1.5 or b1<=q[5] or abs(n1[0])>.99:raise ValueError("unstable_orientation")
    a=np.cross(n1,[1.,0.,0.]);a/=np.linalg.norm(a)
    new=(n1,b1,np.column_stack((a,np.cross(n1,a))),cam)
    blocks,indices=np.unique(groups,return_inverse=True)
    if len(blocks)<6:raise ValueError("sparse_desk")
    score_by_block=np.zeros((len(blocks),score.shape[1]))
    np.add.at(score_by_block,indices,score)
    influence=(score_by_block@inv)[:,:4]
    cov=influence.T@influence
    formal=inv[:4,:4]*sig**2
    corners=np.column_stack(((poly[:,0]-cx)/fx,(poly[:,1]-cy)/fy,np.ones(len(poly))))
    def maximum(M):return np.max(np.sum((corners@M[:3,:3])*corners,axis=1))
    sigma=float(np.sqrt(max(map(maximum,(cov,formal)))))
    # J for n=-p/|p|, estimate both angular degrees of freedom.
    j=(np.eye(3)-np.outer(n1,n1))/np.linalg.norm(p)
    angular=max(np.trace(j@m[:3,:3]@j.T) for m in (cov,formal))
    difference=abs(rays@p-measured)
    residual=float(np.median(difference))
    measured_fraction=float(np.mean(difference<=max(4.*noise,.08)))
    if not np.isfinite([sigma,residual,b1,angular]).all() or sigma<=0 or angular<=0:raise ValueError("unstable_precision")
    if residual>max(3.*noise,.08) or measured_fraction<.65:raise ValueError("no_measured_support")
    return new,dict(samples=len(x),regions=len(blocks),shift_y_px=float(z[3]),movement_deg=float(tilt),
                    sigma_angle_deg=float(np.degrees(np.sqrt(angular))),sigma_px=sigma,error_px=residual,
                    original_median_px=float(np.median(abs(start-measured))),correlation=corr,
                    support=measured_fraction,iterations=i+1,maximum_change_px=float(np.max(abs(corners@(p-old)))))

