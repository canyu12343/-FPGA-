"""Measured plane alignment in a calibrated stereo pair (passive geometry).

The state is a single affine disparity on the measured table, plus a common
vertical registration residual and a linear radiometric response. Only points
already consistent with the observed support enter. No per-pixel search.
"""
import numpy as np
import cv2
from metrology_v6 import canonicalize_pair
from plane_model_v7 import mad


def _cubic(u):
    """Interpolating Keys kernel, finite-support slopes with respect to u."""
    t=np.abs(u)
    inner=t<1.
    v=np.where(inner,1+t*t*(-2.5+1.5*t),2+t*(-4+t*(2.5-.5*t)))
    g=np.sign(u)*np.where(inner,t*(-5+4.5*t),-4+t*(5-1.5*t))
    return np.where(t<2,v,0.),np.where(t<2,g,0.)


def _patch(im,x,y):
    offsets=np.arange(-2,3)
    return im[y[:,None,None]+offsets[None,:,None],x[:,None,None]+offsets].astype(float)


def _interp(values,x,y):
    s=np.arange(-2,3)
    cx,dx=_cubic(x[:,None]-s)
    cy,dy=_cubic(y[:,None]-s)
    def dot(u,v):return np.einsum("ni,nij,nj->n",u,values,v)
    return dot(cy,cx),dot(cy,dx),dot(dy,cx)


def evaluate(z,samples,cam):
    """Symmetric sampling about integer anchors.

    d(x,y) = p . ray.  R_y = L_y + v.  L_x=x+t, R_x=x-k-t,
    k+2t = d(x+t,y-v/2)+dcx.  This includes disparity gradients.
    """
    lp,rp,rays,k=samples
    fx,fy,cx,cy,B,dcx=cam
    a=z[0]/fx
    b=z[1]/fy
    v,gain,bias=z[3:]
    denom=2.-a
    t=(rays@z[:3]+dcx-k-.5*b*v)/denom
    if np.max(abs(t))>.99 or abs(v)>1.5:raise ValueError("off_support")
    L,lx,ly=_interp(lp,t,np.full_like(t,-v*.5))
    R,rx,ry=_interp(rp,-t,np.full_like(t,v*.5))
    slope=(lx+gain*rx)/denom
    J=np.empty((len(L),6))
    J[:,:3]=slope[:,None]*rays
    J[:,0]+=slope*t/fx
    J[:,1]-=slope*.5*v/fy
    J[:,3]=-.5*(ly+gain*ry+b*slope)
    J[:,4]=-R
    J[:,5]=-1.
    return L-gain*R-bias,J


def align(left,right,disp,frac,conf,cam,n,b,sd,max_samples=4000):
    h,w=disp.shape
    fx,fy,cx,cy,B,dcx=cam
    fb=fx*B
    p0=-np.asarray(n)*fb/b
    # Decimated search mask, always evaluated in the original intrinsics.
    step=max(1,h//240)
    offset=3
    crop=np.s_[offset:h-3:step,offset:w-3:step]
    c=conf[crop] if conf is not None else None
    d,ok,_,_=canonicalize_pair(disp[crop],frac,dcx,c,True)
    if c is not None:ok&=(c&16)==0
    sy,sx=np.indices(d.shape)
    X=sx*step+offset
    Y=sy*step+offset
    predicted=((X-cx)/fx*p0[0]+(Y-cy)/fy*p0[1]+p0[2])
    keep=ok&(np.abs(d-predicted)<max(.07,3.*sd))&(predicted>fb/12000)&(predicted<fb/120)
    # Suppress isolated matches, box edges, table edges and background gaps.
    keep&=cv2.blur(keep.astype("f"),(5,5))>.68
    keep&=(X-predicted-dcx>3)&(X-predicted-dcx<w-4)
    y,x=Y[keep],X[keep]
    if len(x)<600:raise ValueError("sparse_desk")
    ids=np.floor(np.arange(min(max_samples,len(x)))*(len(x)/min(max_samples,len(x)))).astype(int)
    x,y=x[ids],y[ids]
    rays=np.column_stack(((x-cx)/fx,(y-cy)/fy,np.ones(len(x))))
    if np.ptp(rays[:,0])<.15 or np.ptp(rays[:,1])<.10:raise ValueError("narrow_support")
    k=np.rint(rays@p0+dcx).astype(int)
    lp,rp=_patch(left,x,y),_patch(right,x-k,y)
    samples=lp,rp,rays,k
    z=np.r_[p0,0.,1.,0.]
    z[5]=np.median(lp[:,2,2]-rp[:,2,2])
    start=z.copy()
    for it in range(10):
        r,J=evaluate(z,samples,cam)
        noise=max(1.,mad(r))
        if it==0:first=float(noise)
        weight=1./(1.+(r/(2.5*noise))**2)
        W=J.T*weight
        A=W@J
        if min(A[2,2],A[3,3])/len(x)<4 or np.linalg.cond(A)>2.e8:raise ValueError("weak_desk_texture")
        delta=-np.linalg.solve(A,W@r)
        z+=delta
        if not (.65<z[4]<1.55 and abs(z[5])<65):raise ValueError("desk_exposure")
        if np.max(abs(rays@delta[:3]))<.0003 and abs(delta[3])<.0003:break
    else:raise ValueError("desk_warp_not_converged")
    r,J=evaluate(z,samples,cam)
    # Spatial blocks capture stripe-specific and tilt-specific residuals.
    weight=1./(1.+(r/(2.5*noise))**2)
    W=J.T*weight
    Ainv=np.linalg.inv(W@J)
    cl=np.zeros((48,6))
    ix=x*8//w+(y*6//h)*8
    np.add.at(cl,ix,W.T*r[:,None])
    if np.sum(np.bincount(ix)>12)<12:raise ValueError("small_baseline_of_support")
    sandwich=Ainv@(cl.T@cl)@Ainv
    cov=Ainv*noise**2+sandwich
    corr=np.corrcoef(J[:,4],J[:,4]*z[4]-r)[0,1]
    if not np.isfinite(corr) or corr<.74:raise ValueError("inconsistent_desk")
    change=np.percentile(abs(rays@(z[:3]-p0)),98)
    if change>max(.025,2.5*sd) or abs(z[3])>.55:raise ValueError("incompatible_desk")
    if max(np.diag(cov)[:3])**.5>max(.07,sd):raise ValueError("uncertain_desk")
    norm=np.linalg.norm(z[:3])
    normal=-z[:3]/norm
    offset=fb/norm
    return normal,float(offset),dict(warp=z.tolist(),prior=start.tolist(),correlation=float(corr),
        initial_noise=first,final_noise=float(mad(r)),samples=len(x),vertical_px=float(z[3]),
        estimated_std=np.sqrt(np.diag(cov)).tolist(),delta_p98_px=float(change),iterations=it+1)

