"""Fit the support plane in a single rectified pair. Return only global parameters.

Use spatially distributed, trusted board samples outside the proposed
carton. Alignment is a small correction to an already supported Q6 plane.
"""
import numpy as np
import cv2
import desk_registration_v9 as reg
from . import surface_native
from .panels import need


def collect(q,c,cam,p,noise,polygon):
    fx,fy,cx,cy,B,dc=cam
    h,w=q.shape
    need(q.shape==c.shape==(480,640) and q.dtype==np.uint16 and c.dtype==np.uint8,"profile_change")
    mask=np.zeros((h,w),"u1")
    cv2.fillConvexPoly(mask,cv2.convexHull(np.rint(polygon*16).astype("i")),1,shift=4)
    exclude=cv2.dilate(mask,np.ones((25,25),"u1"))
    y,x=surface_native.sites(q,c,exclude,cam,p,noise)
    need(len(x)>=240 and np.ptp(y)>=h*.20 and np.ptp(x)>=w*.30,"unbalanced_desk")
    rays=np.column_stack(((x-cx)/fx,(y-cy)/fy,np.ones(len(x))))
    return y,x,rays,np.rint(rays@p+dc).astype(int),(y*4//h)*6+x*6//w,q[y,x]/64.-dc


def iterate(images,rays,cam,pix,k,z):
    fx,fy,_,_,_,dc=cam
    den=2.-z[0]/fx
    need(den>1.,"ill_conditioned_warp")
    t=np.empty(len(rays)+1,"d")
    t[0]=z[3]
    t[1:]=(rays@z[:3]+dc-k-.5*z[3]*z[1]/fy)/den
    l,lx,ly,r,rx,ry=surface_native.projected(images,pix,t)
    a,b=l.std(),r.std()
    need(min(a,b)>=3.,"plain_support")
    gain=float(np.clip(a/b,.65,1.55))
    residual=l-gain*r
    residual-=np.median(residual)
    sd=max(.8,1.4826*np.median(abs(residual)))
    weight=1./(1.+(residual/(2.5*sd))**2)
    # Derivatives of the symmetric left/right samples along the projected
    # ray. Last two unknowns remove global exposure and black-level error.
    slopes=(lx+gain*rx)/den
    f=np.empty((len(rays),6),"d")
    f[:,0]=slopes*(rays[:,0]+t[1:]/fx)
    f[:,1]=slopes*(rays[:,1]-.5*z[3]/fy)
    f[:,2]=slopes
    f[:,3]=-.5*((ly+gain*ry)+z[1]/fy*slopes)
    f[:,4]=1.;f[:,5]=r-r.mean()
    lhs=f.T*weight
    H=lhs@f
    need(np.linalg.cond(H)<1.e7,"unstable_desk")
    step=-np.linalg.solve(H,lhs@residual)
    rho=float(np.mean((l-l.mean())*f[:,5])/(a*b))
    need(np.isfinite(step).all(),"bad_gradient")
    return step[:4],rho


def align(data,table,seed,sd,*,dense=False):
    fx,fy,cx,cy,B,dc=cam=table[-1]
    n,height=table[:2]
    initial=-n*fx*B/height
    poly=reg.project_jacobian(seed,*table,0)[0]
    y,x,rays,k,group,obs=(reg.sites if dense else collect)(*data[2:],cam,initial,sd,poly)
    need(len(np.unique(group))>=6,"insufficient_regions")
    pixels=np.column_stack((y,x,x-k)).astype(np.int32)
    z=np.r_[initial,0.]
    ref=rays@initial
    scale=np.maximum(max(.12,5.*sd),.025*ref)
    for i in range(8):
        change,corr=iterate(data[:2],rays,cam,pixels,k,z)
        z+=change
        need(np.all(abs(rays@z[:3]-ref)<=scale) and abs(z[3])<=.65,"desk_conflict")
        shift=max(np.max(abs(rays@change[:3])),abs(change[3]))
        if shift<.0004:break
    need(shift<=.004 and corr>=.75,"unreliable_alignment")
    value=np.linalg.norm(z[:3])
    axis=-z[:3]/value
    b=fx*B/value
    angle=float(np.degrees(np.arccos(np.clip(axis@n,-1.,1.))))
    need(angle<=1.5 and b>seed[5] and abs(axis[0])<.99,"unstable_normal")
    err=abs(obs-rays@z[:3])
    win=float(np.mean(err<=max(4*sd,.08)))
    need(win>=.65 and np.median(err)<=max(3*sd,.08),"no_measured_support")
    t=np.cross(axis,[1.,0.,0.])
    t/=np.linalg.norm(t)
    return (axis,float(b),np.column_stack((t,np.cross(axis,t))),cam),dict(samples=len(x),
           shift_y_px=float(z[3]),movement_deg=angle,error_px=float(np.median(err)),
           correlation=corr,support=win,iterations=i+1)
