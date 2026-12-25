"""Estimate a small relative vertical correction on existing rectified rays.

The estimate is right source row minus left destination row in pixels.
Never write it to a calibrator or change a measured Q6 value here. Robust
spatial and time splits can reject a tempting but scene-specific correction.
"""
from dataclasses import dataclass
import numpy as np
import cv2
from udp_contest_v9 import reliable, DTYPE

WIDTH, HEIGHT = 640, 480
CENTRES = np.array([320., 240.])
SCALE = np.array([320., 240.])


def basis(xy, terms):
    xy = (np.asarray(xy) - CENTRES) / SCALE
    u,v = xy.T
    if terms not in (1, 3, 6):
        raise ValueError("unsupported residual model")
    return np.column_stack((np.ones(len(xy)), u, v, u*v, u*u, v*v))[:, :terms]


def tile(xy):
    x,y = np.asarray(xy).T
    return np.clip((x*8//WIDTH).astype(int),0,7)+8*np.clip((y*6//HEIGHT).astype(int),0,5)


def rows(frame, max_features=1200):
    """Two estimators on textured, native, valid stereo neighborhoods.

    Return [x_right, y_left, yR-yL, LK estimate, patch rms, horizontal
    disparity, stencil count]. Only correspondences are returned.
    """
    if frame.shape != (HEIGHT,WIDTH) or frame.dtype!=DTYPE:
        raise ValueError("expected one VGA hardware frame")
    empty=np.empty((0,7))
    a=np.ascontiguousarray(frame["left"])
    b=np.ascontiguousarray(frame["right"])
    q=frame["disp_q"]
    c=frame["conf"]
    mask=reliable(q,c) & ((c&0xc0)==0xc0)
    mask[:14]=mask[-14:]=False
    mask[:,:14]=mask[:,-14:]=False
    pts=cv2.goodFeaturesToTrack(a,max_features,.006,10.,mask=mask.view('u1'),blockSize=7)
    if pts is None:return empty
    xy=pts.reshape(-1,2)
    x,y=xy.astype(int).T
    p=xy.copy()
    p[:,0]-=q[y,x].astype('f')/64.
    inside=(p[:,0]>=14.)&(p[:,0]<626.)
    xy,p=xy[inside],p[inside]
    if len(xy)<4:return empty
    def lk(first,second,v,start):
        return cv2.calcOpticalFlowPyrLK(first,second,v.copy(),start.copy(),
             winSize=(13,13),maxLevel=0,criteria=(3,25,.004),
             flags=cv2.OPTFLOW_USE_INITIAL_FLOW,minEigThreshold=5.e-5)
    z,g,e=lk(a,b,xy,p)
    z[~g.ravel().astype(bool)]=p[~g.ravel().astype(bool)]
    back,h,f=lk(b,a,z,xy)
    ok=((g[:,0]!=0)&(h[:,0]!=0)&(e[:,0]<24.)&(f[:,0]<24.)&
        (np.linalg.norm(back-xy,axis=1)<.3)&(abs(z[:,0]-p[:,0])<2.5)&
        (abs(z[:,1]-xy[:,1])<4.)&(z[:,0]>10.)&(z[:,0]<629.))
    left,other=xy[ok],z[ok]
    if len(left)<4:return empty
    d=np.mgrid[-5:6,-5:6].reshape(2,-1)[::-1].T.copy()
    x,y=(left.astype(int)[:,None,:]+d[None]).transpose(2,0,1)
    code=q[y,x].astype(float)/64.
    support=mask[y,x]&(abs(code-code[:,[60]])<1.)
    stable=(support.sum(1)>=40)
    if stable.sum()<4:return empty
    x,y,left,other,support,code=(k[stable] for k in (x,y,left,other,support,code))
    # Approximate the change in horizontal displacement across the patch
    # from the sensor. No alignment or range fit uses dimension labels.
    design=np.column_stack((np.ones(len(d)),d))
    gram=design.T@(support[:,:,None]*design)+np.diag([1.e-6,20.,20.])
    plane=np.linalg.solve(gram,((support*code)@design)[:,:,None])[:,:,0]
    shear=(plane[:,1:]@d.T)
    keep=(np.mean((abs(plane@design.T-code)<.22)&support,axis=1)>=.30)&(abs(shear).max(1)<1.)
    x,y,left,other,support,shear=(k[keep] for k in (x,y,left,other,support,shear))
    if len(x)<3:return empty
    # Subpixel gain-normalized registration, using a different window
    # and local affine disparity from the forward/backward LK check.
    weights=(.5+.5*support)*np.exp(-np.sum(d*d,axis=1)/32.)
    weights/=weights.sum(1,keepdims=True)
    reference=a[y,x].astype(float)
    ref=reference-np.sum(reference*weights,axis=1,keepdims=True)
    sa=np.sqrt(np.sum(ref**2*weights,axis=1))
    base_x=x-shear
    x0=other[:,0]-left[:,0]
    y0=other[:,1]-left[:,1]
    dx,dy=x0.copy().astype(float),y0.copy().astype(float)
    gx=cv2.Sobel(b,cv2.CV_32F,1,0,ksize=3,scale=.125)
    gy=cv2.Sobel(b,cv2.CV_32F,0,1,ksize=3,scale=.125)
    for _ in range(5):
        mx,my=(base_x+dx[:,None]).astype('f'),(y+dy[:,None]).astype('f')
        def sample(k):
            return cv2.remap(k,mx,my,cv2.INTER_LINEAR).astype(float)
        q2=sample(b)
        val=q2-(q2*weights).sum(1,keepdims=True)
        sb=np.sqrt((val**2*weights).sum(1))
        err=ref*(sb/np.maximum(sa,1.))[:,None]-val
        mse=np.sqrt(np.sum(err**2*weights,axis=1))
        w=weights/np.hypot(1.,err/6.)
        jac=np.stack([sample(gx),sample(gy),np.ones_like(err),val],axis=2)
        lhs=jac.transpose(0,2,1)*w[:,None]
        norm=lhs@jac+np.eye(4)*.001
        corr=np.linalg.solve(norm,lhs@err[:,:,None])[:,:2,0]
        dx+=np.clip(corr[:,0],-.35,.35)
        dy+=np.clip(corr[:,1],-.35,.35)
    eig=np.linalg.eigvalsh(norm[:,:2,:2])
    precise=((sa>5.)&(sb>5.)&(eig[:,0]>3.)&(mse/np.maximum(sb,1.)<.45)&
             (abs(dx-x0)<.45)&(abs(dy-y0)<.45))
    return np.column_stack((left[:,0]+dx,left[:,1],dy,y0,mse,-dx,support.sum(1)))[precise]


@dataclass(frozen=True)
class Fit:
    coefficients: tuple
    samples: int
    tiles: int
    condition: float
    groups: int

    def at(self,xy):
        return basis(xy,len(self.coefficients))@self.coefficients

    def extent(self):
        grid=np.mgrid[0:641:16,0:481:16].reshape(2,-1).T
        return float(np.max(np.abs(self.at(grid))))


def estimate(sets, terms=3):
    """First equalize frames. Cap the influence of a very dense tile."""
    usable=[t for t in sets if len(t)>=6]
    if not usable:
        raise ValueError("low_texture")
    cloud=np.vstack(usable)
    if not np.isfinite(cloud).all() or cloud.shape[1]!=7:
        raise ValueError("invalid rays")
    counts=tile(cloud[:,:2])
    if len(np.unique(counts))<terms+1:
        raise ValueError("poor_coverage")
    weight=np.concatenate([1./np.sqrt(np.bincount(tile(k[:,:2]))[tile(k[:,:2])]*max(1.,len(k)/60.)) for k in usable])
    x=basis(cloud[:,:2],terms)
    y=cloud[:,2]
    b=np.zeros(terms)
    for _ in range(10):
        r=x@b-y
        noise=np.clip(1.4826*np.median(abs(r-np.median(r))),.04,.4)
        w=weight/np.hypot(1.,r/noise)
        normal=(x.T*w)@x
        condition=float(np.linalg.cond(normal))
        if not np.isfinite(condition) or condition>2000:
            raise ValueError("uncertain_direction")
        step=np.linalg.solve(normal,x.T@(w*r))
        b-=step
        if max(abs(step))<.0001:break
    return Fit(tuple(float(k) for k in b),len(y),len(np.unique(counts)),condition,len(usable))
