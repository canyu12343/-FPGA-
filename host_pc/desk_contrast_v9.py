"""Photometric evidence from an independently captured, stationary empty desk.

A reference may help locate a contour. Geometry and foreground depth must still
be supported by the measured FPGA disparity map. No dimension or depth labels.
"""
import numpy as np
import cv2
from plane_model_v7 import mad


def register(img,ref,desk):
    h,w=img.shape
    if img.dtype!=np.uint8 or ref.dtype!=np.uint8 or ref.shape!=(h,w):
        raise ValueError("empty_reference_format")
    # Fit gain, offset and residual translation from distributed desk pixels.
    # Linearized spatial terms are diagnostics. Reject real motion rather
    # than resampling a stale view to make the two frames look stationary.
    y,x=np.nonzero(desk[2:-2:4,2:-2:4])
    x=2+x*4
    y=2+y*4
    if len(x)<400 or min(np.mean(x<w/3),np.mean(x>2*w/3))<.06:
        raise ValueError("insufficient_reference_overlap")
    ii=np.linspace(0,len(x)-1,min(8192,len(x)),dtype=int)
    x,y=x[ii],y[ii]
    a=ref[y,x].astype(float)
    b=img[y,x].astype(float)
    dx=(ref[y,x+1].astype(float)-ref[y,x-1])*.5
    dy=(ref[y+1,x].astype(float)-ref[y-1,x])*.5
    matrix=np.stack((a,np.ones_like(a),dx,dy),axis=1)
    fit=np.array([1.,np.median(b-a),0.,0.])
    for k in range(5):
        residual=b-matrix@fit
        scale=max(1.,mad(residual))
        wt=1/(1+(residual/(2.8*scale))**2)
        # A regularizer avoids unstable gain estimates on a completely
        # uniform desk. It does not count as evidence for registration.
        reg=np.diag([250.,.01,20.,20.])
        fit=np.linalg.solve((matrix.T*wt)@matrix+reg,(matrix.T*wt)@b+reg[:,0])
    gain,offset,sx,sy=fit
    shift=np.hypot(sx,sy)/max(.1,gain)
    err=b-(gain*a+offset)
    noise=max(.8,mad(err))
    if not np.isfinite(fit).all() or shift>.30 or not .80<=gain<=1.20 or abs(offset)>20:
        raise ValueError("stale_empty_reference")
    if noise>5. or np.mean(abs(err)<max(4.,3.*noise))<.75:
        raise ValueError("unregistered_reference")
    return ref.astype("f")*np.float32(gain)+np.float32(offset),dict(
        gain=float(gain),black=float(offset),motion_px=float(shift),sigma=float(noise))


def changed_region(images,reference,plane,d,valid,dcx,sd):
    if len(reference)!=2:raise ValueError("empty_reference_pair")
    refs,stats=zip(*(register(im,ref,plane["mask"]) for im,ref in zip(images,reference)))
    left,right=images
    h,w=left.shape
    def change(img,ref,level):
        diff=abs(img.astype("f")-ref)
        s=cv2.blur(np.minimum(100.,diff),(3,3))
        return s>max(8.,5*level["sigma"])
    changed,other=tuple(change(*x) for x in zip(images,refs,stats))
    kernel=cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(5,5))
    filled=cv2.morphologyEx(changed.astype("uint8"),cv2.MORPH_CLOSE,kernel)
    filled=cv2.morphologyEx(filled,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
    count,labels,blobs,_=cv2.connectedComponentsWithStats(filled,8)
    witness=valid&(d-plane["desk"]>1.8*sd)&(plane["desk"]>.25)
    y,x=np.nonzero(witness&(labels!=0))
    if len(y)<30:raise ValueError("no_changed_depth")
    rx=np.rint(x-d[y,x]-dcx).astype(np.int32)
    both=(rx>=0)&(rx<w)&other[y,np.clip(rx,0,w-1)]
    voted=np.bincount(labels[y[both],x[both]],minlength=count)
    matched=np.bincount(labels[y,x],minlength=count)
    choices=[]
    for i in np.flatnonzero(voted[1:]>=25)+1:
        x0,y0,s,t,area=blobs[i]
        if min(s,t)<6 or min(x0,y0,w-x0-s,h-y0-t)<3 or area<max(80,.32*s*t):continue
        if voted[i]<max(.04*area,.52*matched[i]):continue
        choices.append((voted[i]*np.sqrt(voted[i]/area),i))
    if not choices:raise ValueError("no_supported_change")
    choices.sort(reverse=True)
    if len(choices)>1 and choices[1][0]>=.65*choices[0][0]:
        raise ValueError("ambiguous_desk_change")
    idx=choices[0][1]
    mask=labels==idx
    shift=float(np.median(left[mask].astype("f")-refs[0][mask]))
    pol=1 if shift>=0 else -1
    return mask,pol,refs,dict(eyes=stats,area=int(mask.sum()),votes=int(voted[idx]),contrast=shift)

