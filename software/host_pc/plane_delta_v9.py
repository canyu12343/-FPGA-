"""Subpixel displacement relative to the observed desk, without searching disparities.
Used as independent evidence for small, low-parallax targets only.
"""
import numpy as np
import cv2
from contest_locator_v9 import mad
from udp_contest_v9 import reliable
from desk_registration_v9 import patch,stereo


def register(pair,cam,p,y,x):
    fx,fy,cx,cy,B,dc=cam
    h,w=pair[0].shape
    use=(y>4)&(y<h-5)&(x>7)&(x<w-8)
    x=x[use];y=y[use]
    rays=np.column_stack(((x-cx)/fx,(y-cy)/fy,np.ones(len(x))))
    integer=np.rint(rays@p+dc).astype(int)
    use=np.flatnonzero((x-integer>=7)&(x-integer<w-7)&(integer>0))
    if len(use)<50:raise ValueError("no_optical_baseline")
    # Stratified in scan order. Samples are chosen before looking at the alleged elevation.
    if len(use)>640:use=use[np.linspace(0,len(use)-1,640,dtype=int)]
    k=integer[use]
    x,y=x[use],y[use]
    rays=rays[use]
    tiles=patch(pair[0],y,x),patch(pair[1],y,x-k)
    z=np.r_[p,0.]
    delta=np.zeros(2)
    for it in range(3):
        left,right,a,b=stereo(tiles,rays,k,cam,z)
        s=min(left.std(),right.std())
        if s<3.:raise ValueError("low_texture")
        gain=np.clip(left.std()/right.std(),.65,1.55)
        H=(a[:,2:]-gain*b[:,2:])
        F=np.column_stack((H,np.ones(len(x)),right-right.mean()))
        v=left-gain*right
        v-=np.median(v)
        err=max(.8,mad(v))
        weight=1./np.sqrt(1+(v/(2.5*err))**2)
        wt=F.T*weight
        gram=wt@F
        if np.linalg.cond(gram)>1.e7:raise ValueError("unsupported_optical_rays")
        J=np.linalg.solve(gram,wt)
        step=-J@v
        delta+=step[:2]
        z[2:]+=step[:2]
        if abs(delta[0])>.65 or abs(delta[1])>.45:raise ValueError("large_shift")
        if np.max(np.abs(step[:2]))<.001:break
    e=v+F@step
    sig=max(.6,mad(e))
    rho=float(np.corrcoef(left,right)[0,1])
    if rho<.75 or not np.isfinite(rho):raise ValueError("local_mismatch")
    block=x//5+(w//5+1)*(y//5)
    infl=np.bincount(block,weights=e*J[0])
    info=np.bincount(block,weights=J[0]**2)
    n_eff=float(info.sum()**2/max(1.e-18,info@info))
    se=float(np.sqrt(infl@infl+sig**2*(J[0]@J[0])))
    return dict(dx=float(delta[0]),vertical=float(delta[1]),sigma=se,effective=n_eff,
                rho=rho,n=len(x),noise=sig)


def measure(pair,q,c,cal,p,sigma,box,poly=None):
    cam=tuple(cal[k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    fx,fy,cx,cy,B,dc=cam
    x0,y0,x1,y1=map(int,box)
    a,b=max(0,x0-30),max(0,y0-30)
    sl=np.s_[b:y1+31,a:x1+31]
    h,w=q[sl].shape
    y,x=np.ogrid[b:b+h,a:a+w]
    if poly is None:mask=((x>=x0)&(x<=x1)&(y>=y0)&(y<=y1)).astype('u1')
    else:
        mask=np.zeros((h,w),"u1")
        cv2.fillPoly(mask,[np.rint(poly-[a,b]).astype("i")],1)
    table=(x-cx)/fx*p[0]+(y-cy)/fy*p[1]+p[2]
    delta=q[sl]/64.-dc-table
    valid=reliable(q[sl],c[sl])&(table>fx*B/9000.)
    outer=(cv2.dilate(mask,np.ones((23,23),"u1"))==0)&valid&(abs(delta)<max(.12,4.*sigma))
    if outer.sum()<200:raise ValueError("no_lateral_support")
    def displacement(inside):
        yy,xx=np.nonzero(inside)
        return register(pair,cam,p,yy+b,xx+a)
    ring=displacement(outer)
    core=cv2.erode(mask,np.ones((5,5),"u1"))>0
    edge=cv2.dilate(mask,np.ones((3,3),"u1"))>0
    body=displacement(edge)
    a0=core&valid
    if a0.sum()<35:raise ValueError("little_measured_elevation")
    d0=delta[a0]
    center=float(np.median(d0)-np.median(delta[outer]))
    result=dict(whole=body,ring=ring,delta=body["dx"]-ring["dx"],sd=float(np.hypot(body["sigma"],ring["sigma"])),
                central=center,spread=max(sigma,mad(d0)),raw_count=len(d0),sigma=sigma)
    try:
        inside=displacement(core)
        result.update(inside=inside,inner=inside["dx"]-ring["dx"],
                      se=float(np.hypot(inside["sigma"],ring["sigma"])))
    except (ValueError,np.linalg.LinAlgError):pass
    return result
