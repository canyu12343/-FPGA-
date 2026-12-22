"""Independent desk calibration with an operator-declared empty field.

Only trusted hardware Q6 initializes the plane. A single global optical
registration can refine the three plane coefficients and one vertical
residual. Neither eye nor the hardware disparity raster is warped here.
"""
import numpy as np
import cv2
from desk_registration_v9 import patch,optical,sites
from silhouette_seed_v10 import support,check_planes,scene_dict,unpack
from udp_contest_v9 import reliable,CLOCK
from . import measure as m,burst,follow
from .panels import need


def align(images,q,c,table,noise):
    n,b,_,cam=table
    fx,fy,cx,cy,B,dc=cam
    fb=fx*B
    initial=-n*fb/b
    # There is no object to exclude on the blank. The ignored sensor margin
    # in sites() already excludes this off-sensor polygon.
    edge=np.array([[-40.,-40.],[-35.,-40.],[-35.,-35.],[-40.,-35.]])
    y,x,rays,k,group,obs=sites(q,c,cam,initial,noise,edge)
    need(len(np.unique(group))>=6,"sparse_support")
    tiles=patch(images[0],y,x),patch(images[1],y,x-k)
    z=np.r_[initial,0.]
    old=rays@initial
    for _ in range(8):
        step,diag=optical(tiles,rays,k,cam,z)
        z+=step
        need(np.isfinite(z).all() and abs(z[3])<=.65 and
             np.all(abs(rays@z[:3]-old)<=np.maximum(max(.12,5.*noise),.025*old)),"desk_conflict")
        motion=max(float(np.max(abs(rays@step[:3]))),abs(step[3]))
        if motion<.0004:break
    need(motion<=.004 and diag["corr"]>=.75,"unreliable_alignment")
    new=-z[:3]/np.linalg.norm(z[:3])
    angle=float(np.degrees(np.arccos(np.clip(n@new,-1.,1.))))
    height=fb/np.linalg.norm(z[:3])
    need(angle<=1.5 and height>3. and abs(new[0])<.99,"unstable_normal")
    err=abs(obs-rays@z[:3])
    need(np.mean(err<=max(4.*noise,.08))>=.65 and np.median(err)<=max(3.*noise,.08),
         "no_measured_support")
    data=dict(n=new.tolist(),b=float(height),cam=cam)
    return unpack(data),float(z[3]),dict(used=int(len(x)),angle_deg=angle,
        residual_px=float(np.median(err)),correlation=float(diag["corr"]))


def mad(x):
    return 1.4826*float(np.median(abs(x-np.median(x))))


class Eye:
    """Validate the background in four areas and estimate only a global gain and bias."""
    def __init__(self,reference):
        h,w=reference.shape
        need(reference.dtype==np.float32 and np.isfinite(reference).all() and
             reference.std()>4 and np.mean(reference>=250)<.15,"weak_background")
        self.back=reference
        self.back.flags.writeable=False
        self.pos=np.s_[10:-10:7,10:-10:7]
        y,x=np.mgrid[:h,:w]
        self.region=((x[self.pos]>=w*.5)+2*(y[self.pos]>=h*.5)).ravel()
        b=reference[self.pos].ravel().astype(float)
        self.A=np.column_stack((b,np.ones_like(b)))
        self.good=(b>4)&(b<250)
        self.gradient=[cv2.Sobel(reference,cv2.CV_32F,1-i,i,ksize=3,scale=.125) for i in (0,1)]

    def light(self,image):
        need(image.shape==self.back.shape and image.dtype==np.uint8,"different_sensor")
        target=image[self.pos].ravel().astype(float)
        valid=self.good&(target>4)&(target<250)
        need(valid.mean()>.32,"dark_support")
        p=np.array([1.,0.])
        A=self.A
        for _ in range(5):
            delta=target-A@p
            sig=max(1.5,mad(delta[valid]))
            w=valid/(1.+(delta/(2.5*sig))**2)
            at=A.T*w
            step=np.linalg.solve(at@A,at@delta)
            p+=step
            if max(abs(step)*[100.,1.])<.025:break
        gain,bias=p
        need(.60<gain<1.60 and abs(bias)<48,"reference_changed")
        expected=A@p
        err=target-expected
        noise=max(1.5,mad(err[valid]))
        fits=valid&(abs(err)<=3.*noise)
        need(noise<12. and mad(expected[fits])>max(4.,1.75*noise),"unregistered_desk")
        count=0
        for j in range(4):
            mask=(self.region==j)&fits
            if mask.sum()<max(80,.35*np.sum(self.region==j)):continue
            a,b=target[mask],expected[mask]
            a-=a.mean()
            b-=b.mean()
            if a@b>.60*float(np.linalg.norm(a)*np.linalg.norm(b)):count+=1
        need(count>=3,"reference_not_global")
        # Do not silently adjust camera motion. Measure residual displacement on
        # the inlier pixels and withdraw if the stationary-rig assumption fails.
        J=np.column_stack([a[self.pos].ravel()[fits] for a in self.gradient])*gain
        delta=np.linalg.solve(J.T@J,J.T@err[fits])
        need(max(abs(delta))<.3,"moved_desk")
        back=self.back*np.float32(gain)+np.float32(bias)
        return back,self.gradient[0]*np.float32(gain),self.gradient[1]*np.float32(gain),noise


class Setup:
    def __init__(self,cam,background,q,c,*,refine=True):
        check_planes(tuple(a.astype("u1") for a in background),q,c)
        self.eyes=tuple(Eye(b) for b in background)
        self.cam=cam
        self.shape=q.shape
        measured,self.noise,self.n=support(q,c,cam)
        self.table=measured
        self.y=0.
        self.optics=None
        if refine:self.table,self.y,self.optics=align(background,q,c,measured,self.noise)
        self.model=scene_dict(self.table)
        n,b,_,(fx,fy,cx,cy,B,dc)=self.table
        r,s=np.mgrid[8:q.shape[0]-8:5,8:q.shape[1]-8:5]
        self.rs=r,s
        self.d=dc-fx*B/b*(n[0]*(s-cx)/fx+n[1]*(r-cy)/fy+n[2])
        self.mask=(self.d-dc>fx*B/12000.)&reliable(q[r,s],c[r,s])
        self.validated(q,c)
        self.origin=None

    @classmethod
    def capture(cls,geom,frames,*,refine=True):
        images,_=burst.guard(frames,geom)
        for f in frames:geom.identity(f)
        geom.check(frames[-1])
        q,c=m.planes(frames[-1])[2:]
        me=cls(m.camera(geom),images.mean(0,dtype="f"),q,c,refine=refine)
        me.origin=m.identity(frames[-1])
        return me

    def validated(self,q,c):
        r,s=self.rs
        q,c=q[r,s],c[r,s]
        v=reliable(q,c)&self.mask
        supported=v&(abs(q/64.-self.d)<max(.13,4.*self.noise))
        need(np.sum(supported)>=max(80.,.32*np.sum(self.mask)) and
             np.ptp(r[supported])>=.2*self.shape[0] and np.ptp(s[supported])>=.3*self.shape[1],
             "desk_unsupported")

    def check(self,data):
        check_planes(data[:2],*data[2:])
        need(data[0].shape==self.shape,"different_sensor")
        self.validated(*data[2:])
        return tuple(b.light(im) for b,im in zip(self.eyes,data[:2],strict=True))

    def read(self,geom,f):
        geom.identity(f)
        key=m.identity(f)
        need(self.origin and follow.profile(self.origin,key) and self.cam==m.camera(geom),"profile_change")
        age=(int(key["tick"])-int(self.origin["tick"]))&0xffffffffffffffff
        gap=(key["id"]-self.origin["id"])&0xffffffff
        need(0<age<=180*CLOCK and 0<gap<=5500 and .025*CLOCK<age/gap<.045*CLOCK,"reference_expired")
        need(f["certificate"]["loc_ok"] and not f["certificate"]["loc_error"] and
             not m.describe(f)["dim"],"bad_input")
        return m.planes(f)
