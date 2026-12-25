"""Distributed registration of the desk, constrained by real Q6 samples.

This estimates four global parameters. Correspondences are never emitted
as a disparity image. Image derivatives refer to the *rectified* pair.
"""
import cv2
import numpy as np
import desk_registration_v9 as prior
from rigid_kernels_v9 import project_jacobian
RES=4096
KX,DX=prior.kernel(np.arange(-RES,RES+1)/RES,5)
KX=np.ascontiguousarray(KX,dtype='f')
DX=np.ascontiguousarray(DX,dtype='f')

def sample(pair,s,e):
    # The vertical shift is shared by all samples. Apply its kernel once,
    # before gathering the horizontal neighbourhood for each ray.
    im,y,x=pair
    ky,dy=prior.kernel(e,4)
    xx=x+np.rint(s).astype(int)
    index=np.rint((s+x-xx)*RES).astype(int)+RES
    if xx.min()<5 or xx.max()>=im.shape[1]-5:raise ValueError("support margin")
    I=xx[:,None]+np.arange(-5,6)
    J=y[:,None]
    def take(k):return cv2.filter2D(im,cv2.CV_32F,k.astype('f')[:,None])[J,I]
    src=take(ky)
    dot=lambda a,b:np.einsum("ij,ij->i",a,b).astype(float)
    k=KX[index]
    return dot(src,k),dot(src,DX[index]),dot(take(dy),k)

def term(pair,rays,k,cam,z):
    fx,fy,cx,cy,B,dcx=cam
    den=2.-z[0]/fx
    e=z[3]
    s=(rays@z[:3]+dcx-k-.5*e*z[1]/fy)/den
    if np.max(abs(s))>1.5 or abs(e)>.75:raise ValueError("desk warp bound")
    a,ax,ay=sample(pair[0],s,-.5*e)
    b,bx,by=sample(pair[1],-s,.5*e)
    if min(a.std(),b.std())<3.:raise ValueError("plain table")
    gain=np.clip(a.std()/b.std(),.65,1.55)
    rho=float(np.corrcoef(a,b)[0,1])
    res=a-gain*b
    res-=np.median(res)
    sig=max(.8,float(prior.mad(res)))
    w=1./(1.+(res/(2.5*sig))**2)
    xder=(ax+gain*bx)/den
    yder=-.5*(ay+gain*by+xder*z[1]/fy)
    F=np.column_stack((xder*(rays[:,0]+s/fx),xder*(rays[:,1]-.5*e/fy),xder,yder,
                       np.ones(len(k)),b-b.mean()))
    H=F.T@(F*w[:,None])
    if np.linalg.cond(H)>1.e7:raise ValueError("unstable table")
    inv=np.linalg.inv(H)
    step=-inv@(F.T@(w*res))
    return step[:4],rho,sig,F*(w*res)[:,None],inv

def register(images,q6,conf,scene,q,noise,nmax=22000,lowpass=.62):
    n,b,A,cam=scene
    fx,fy,cx,cy,B,dc=cam
    initial=-n*fx*B/b
    poly=project_jacobian(q,*scene,0)[0]
    y,x,rays,k,group,obs=prior.sites(q6,conf,cam,initial,noise,poly,nmax=nmax)
    if len(x)<1200:raise ValueError("too little distributed support")
    def prep(im):
        if im.dtype!=np.uint8 or im.shape!=q6.shape:raise ValueError("invalid sensor")
        f=im.astype('f')
        return cv2.GaussianBlur(f,(7,7),lowpass) if lowpass else f
    pair=((prep(images[0]),y,x),(prep(images[1]),y,x-k))
    z=np.r_[initial,0.]
    ref=rays@initial
    bound=np.maximum(max(.12,5.*noise),.025*ref)
    for i in range(9):
        step,rho,sig,score,inv=term(pair,rays,k,cam,z)
        if not np.isfinite(step).all():raise ValueError("alignment derivative")
        z+=step
        if np.max(abs(rays@z[:3]-ref)/bound)>1 or abs(z[3])>.65:raise ValueError("Q6 disagreement")
        movement=max(np.max(abs(rays@step[:3])),abs(step[3]))
        if movement<.00035:break
    if movement>.004 or rho<.75:raise ValueError("poor table alignment")
    p=z[:3]
    n1=-p/np.linalg.norm(p)
    b1=fx*B/np.linalg.norm(p)
    angle=float(np.rad2deg(np.arccos(np.clip(n@n1,-1.,1.))))
    if angle>1.5 or b1<=q[5] or abs(n1[0])>=.99:raise ValueError("normal changed")
    sets,ix=np.unique(group,return_inverse=True)
    if len(sets)<6:raise ValueError("clustered evidence")
    block=np.zeros((len(sets),6))
    np.add.at(block,ix,score)
    influence=(block@inv)[:,:4]
    corners=np.column_stack(((poly[:,0]-cx)/fx,(poly[:,1]-cy)/fy,np.ones(len(poly))))
    sigma=max(.002,max(float(np.sqrt(np.max(np.sum((corners@c[:3,:3])*corners,axis=1))))
                       for c in (influence.T@influence,inv*sig**2)))
    residual=abs(obs-rays@p)
    support=float(np.mean(residual<=max(.08,4.*noise)))
    err=float(np.median(residual))
    if support<.65 or err>max(.08,3*noise):raise ValueError("insufficient Q6 support")
    if not np.isfinite([sigma,b1,angle,z[3],rho]).all():raise ValueError("nonfinite")
    ax=np.cross(n1,[1.,0.,0.]);ax/=np.linalg.norm(ax)
    basis=np.column_stack((ax,np.cross(n1,ax)))
    return (n1,b1,basis,cam),dict(samples=len(x),regions=len(sets),shift_y_px=float(z[3]),
       movement_deg=angle,error_px=err,correlation=rho,iterations=i+1,support=support,
       sigma_px=sigma,original_median_px=float(np.median(abs(obs-ref))),
       maximum_change_px=float(np.max(abs(corners@(p-initial)))),model='paired_support')

