"""Adaptive region contrast for oriented contour observations.
The two class means are estimated from the current pair, per eye.
"""
import numpy as np
import cv2
from functools import lru_cache


@lru_cache(maxsize=48)
def _grid(band,num,slope,pitch,steps):
    """Pure sampling plan, independent of camera, pose, image and object identity."""
    frac=np.linspace(.10,.90,num)-.5
    a,b=np.meshgrid(np.arange(-band,band+.01,pitch),np.linspace(-slope,slope,13))
    a,b=a.ravel(),b.ravel()
    index=np.rint(steps*1.+(a[:,None]+b[:,None]*frac)/pitch).astype(np.int32)
    index*=num
    index+=np.arange(num,dtype=np.int32)
    index.flags.writeable=False
    return a,b,index


def levels(im,mask,shift,polarity):
    y,x=np.nonzero(mask)
    if x.size<60:return None
    dx=round(shift)
    pad=30
    x0,x1=max(0,x.min()-pad),min(mask.shape[1],x.max()+pad+1)
    y0,y1=max(0,y.min()-pad),min(mask.shape[0],y.max()+pad+1)
    if x0-dx<0 or x1-dx>im.shape[1]:return None
    roi=im[y0:y1,x0-dx:x1-dx]
    sub=mask[y0:y1,x0:x1].astype(np.uint8)
    dist=cv2.distanceTransform(sub,cv2.DIST_L2,5)
    out=cv2.distanceTransform(1-sub,cv2.DIST_L2,5)
    fg=roi[dist>min(5.,.40*dist.max())]
    bg=roi[(out>7.)&(out<26.)]
    if len(fg)<32 or len(bg)<128:return None
    def trimmed(sample):
        a,b=np.percentile(sample,[4,96])
        return float(np.clip(sample,a,b).mean())
    l,h=trimmed(bg),trimmed(fg)
    if polarity*(h-l)<9.:return None
    return ((l+h)*.5, (h-l)*.5)


def oriented(im,uv,band,polarity,params,*,cached=False):
    """Change in integrated class cost as a line moves in local normal coordinates."""
    center,scale=params[:2]
    ref=params[2] if len(params)>2 else None
    hull=cv2.convexHull(uv.astype("f"),returnPoints=False).ravel()
    for i,j in zip(hull,np.roll(hull,-1)):
        base,t=uv[i],uv[j]-uv[i]
        length=np.linalg.norm(t)
        if length<3.5:continue
        normal=np.array([-t[1],t[0]])/length
        f=np.linspace(.10,.90,max(10,min(128,int(length*1.1))))
        frac=f-.5
        pitch=.125 if band<=3. else .25
        extent=1.5*band+4
        steps=int(np.ceil(extent/pitch))
        radius=pitch*np.arange(-steps,steps+1)
        pts=base+t*f[:,None]+radius[:,None,None]*normal
        field=cv2.remap(im,pts.astype("f"),None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
        # Bounded log likelihood ratio for two locations on opposite sides.
        evidence=np.clip((field-center)/scale,-1.65,1.65)
        if ref is not None:
            # Expected camera intensity is an area mixture. The desk term
            # comes from a separately captured registered pair. Weak local
            # contrasts carry very little signed evidence.
            bg=cv2.remap(ref,pts.astype("f"),None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
            gap=center+scale-bg
            contrast=2.*scale
            normalized=np.clip(gap/contrast,-1.5,1.5)
            eta=2.*(field-bg)/contrast-gap/contrast
            evidence=.25*evidence+.75*np.clip(eta*normalized,-1.8,1.8)
        energy=np.vstack((np.zeros(len(f)),np.cumsum((evidence[1:]+evidence[:-1])*.5,axis=0)))*pitch
        energy-=energy[steps].copy()
        slope=min(1.2*band,.21*length)
        r1=round(.875/pitch)
        if cached:
            a,b,index=_grid(band,len(f),slope,pitch,steps)
            v=energy.ravel()[index].mean(axis=1)
            # Precompute signed contrasts once per pixel before the many-to-one lookup.
            difference=evidence[2*r1:]-evidence[:-2*r1]
            contrast=difference.ravel()[index-r1*len(f)]
        else:
            angles=np.linspace(-slope,slope,13)
            shifts=np.arange(-band,band+.01,pitch)
            aa,bb=np.meshgrid(shifts,angles)
            a=aa.ravel()
            b=bb.ravel()
            line=steps*1.+(a[:,None]+b[:,None]*frac)/pitch
            row=np.rint(line).astype(np.int32)
            col=np.arange(len(f))
            v=energy[row,col].mean(axis=1)
            contrast=evidence[row+r1,col]-evidence[row-r1,col]
        delta=contrast.mean(axis=1)
        score=-v+.22*delta-.12*(a/band)**2-.15*(b/slope)**2
        best=int(score.argmax())
        if abs(a[best])>=band or delta[best]<.22:continue
        near=(abs(a-a[best])<.56)&(abs(b-b[best])<1.05)
        weights=np.exp((score[near]-score[best])/.025)
        mid=np.average(a[near],weights=weights)
        tilt=np.average(b[near],weights=weights)
        f=np.array([.15,.50,.85])
        pts=base+t*f[:,None]+(mid+tilt*(f-.5))[:,None]*normal
        weight=min(1.,delta[best]/1.05)*min(1.,np.sqrt(length/15.))
        yield i,j,f,normal,pts,weight,polarity

