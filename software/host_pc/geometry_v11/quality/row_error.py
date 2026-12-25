"""Measure *vertical* rectification error on native matched texture.

The reference is the original FPGA horizontal Q6 code. Horizontal shifts,
sloped surfaces, gain and offset are nuisance variables and eliminated
before reading the vertical residual. Nothing here produces disparity,
changes coordinates in a received frame, or estimates object dimensions.
Positive dy means the feature is lower on the right rectified sensor.
"""
import cv2
import numpy as np
from ..panels import need

R=5
STEP=12
GRID=(8,6)


def optics(eye):
    need(eye.dtype==np.uint8 and eye.shape==(480,640),"unexpected_eye")
    image=cv2.GaussianBlur(eye.astype("f"),(5,5),.80)
    # The extra perpendicular smoothing in a 3x3 Sobel attenuates
    # the derivative relative to the image and biases the fitted shift.
    kernel=np.array([[1.,-8.,0.,8.,-1.]],dtype="f")/12.
    gx=cv2.filter2D(image,-1,kernel)
    gy=cv2.filter2D(image,-1,kernel.T)
    return np.stack((image,gx,gy),axis=-1)


def candidates(q,c,offset):
    need(c.shape==q.shape==(480,640),"unexpected_shape")
    need(0<=offset[0]<STEP and 0<=offset[1]<STEP,"phase")
    # Prefer independent windows. The same texture in consecutive
    # exposures is never counted as a different physical calibration.
    y,x=np.mgrid[R+4+offset[1]:480-R-4:STEP,R+4+offset[0]:640-R-4:STEP]
    a,b=x.ravel(),y.ravel()
    disp=q[b,a].astype("f")*(1./64.)
    good=((c[b,a]&211)==195)&(disp>=2.)&(disp<96.)&(a-disp>R+4.)
    return a[good],b[good],disp[good]


def normals(s,w):
    return s.transpose(0,2,1)@(s*w[...,None])


def estimate(left,right,q,conf,offset=(0,0)):
    x,y,d=candidates(q,conf,offset)
    empty=np.empty((0,5))
    if not len(d):return empty
    # Drop mixed support before evaluating image derivatives.
    j,i=np.mgrid[-R:R+1,-R:R+1]
    u,v=i.reshape(1,-1),j.reshape(1,-1)
    a,b=x[:,None]+u,y[:,None]+v
    diff=q[b,a]*(1./64.)-d[:,None]
    observed=((conf[b,a]&18)==2)&(abs(diff)<.95)
    support=observed.sum(1)>=.64*observed.shape[1]
    if not support.any():return empty
    x,y,d=x[support],y[support],d[support]
    a,b=a[support],b[support]
    usable=observed[support]
    # Symmetric sampling around the integer disparity avoids resampling
    # just one eye by a half pixel on every other subpixel phase.
    half=.5*(d-np.rint(d))[:,None]
    yy=b.astype("f")
    l=cv2.remap(optics(left),a.astype("f")+half,yy,cv2.INTER_CUBIC)
    r=cv2.remap(optics(right),a.astype("f")+half-d[:,None],yy,cv2.INTER_CUBIC)
    keep=(np.min(l[:,:,0],axis=1)>0.)&(np.min(r[:,:,0],axis=1)>0.)
    # Exclude clipped pixels and do not extrapolate into invalid support.
    w=(usable&(l[:,:,0]>3.)&(r[:,:,0]>3.)&(l[:,:,0]<252.)&(r[:,:,0]<252.)).astype("f")
    n=np.maximum(1.,w.sum(1))[:,None]
    def normalize(img):
        intensity,gx,gy=img.transpose(2,0,1)
        a=intensity-(intensity*w).sum(1,keepdims=True)/n
        amp=np.sqrt((a*a*w).sum(1,keepdims=True)/n)
        denom=np.maximum(amp,1.)
        return a/denom,gx/denom,gy/denom,amp[:,0]
    ln,lx,ly,lv=normalize(l)
    rn,rx,ry,rv=normalize(r)
    keep&=(n[:,0]>=68)&(lv>=4.)&(rv>=4.)&(lv<1.8*rv)&(rv<1.8*lv)
    keep&=((w*ln*rn).sum(1)/n[:,0]>.72)
    if not keep.any():return empty
    dx=.5*(lx[keep]+rx[keep])
    dy=.5*(ly[keep]+ry[keep])
    # Eliminate the local mean, gain, horizontal translation and both
    # horizontal slopes. A diagonal edge alone is not an epipolar witness.
    design=np.stack([np.ones_like(dx),.5*(ln[keep]+rn[keep]),dx,
           dx*(u/R),dx*(v/R),dy],axis=2).astype(float)
    delta=ln[keep]-rn[keep]
    weight=w[keep].astype(float)
    start=weight
    for _ in range(2):
        h=normals(design,weight)
        inv=np.linalg.inv(h+1.e-5*np.eye(6))
        rhs=design.transpose(0,2,1)@(weight*delta)[...,None]
        params=(inv@rhs)[:,:,0]
        residual=delta-np.einsum('ijk,ik->ij',design,params)
        weight=start/np.hypot(1.,residual/.24)
    count=weight.sum(1)
    rms=np.sqrt((weight*residual**2).sum(1)/count)
    leverage=1./np.sqrt(count*inv[:,5,5])
    ux,vy=params[:,2],params[:,5]
    ok=((leverage>.088)&(rms<.34)&(abs(ux)<.72)&(abs(vy)<1.45)&
        (np.linalg.norm(params[:,3:5],axis=1)<1.25)&(count>55))
    return np.column_stack(((x-d)[keep],y[keep],vy,rms,leverage))[ok]


def cells(values):
    """One signed observation per populated 80x80 tile."""
    need(values.ndim==2 and values.shape[1]==5,"row_samples")
    ix,iy=(values[:,:2]//80.).astype(int).T
    labels=ix+iy*GRID[0]
    rows=[]
    for label in np.unique(labels):
        a=values[labels==label]
        if len(a)<4:continue
        med=np.median(a,axis=0)
        spread=float(np.median(abs(a[:,2]-med[2])))
        rows.append([label,len(a),*med[:3],spread])
    return np.array(rows,dtype=float).reshape(-1,6)
