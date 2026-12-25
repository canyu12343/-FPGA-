"""A past estimate may be inspected only while its target is still supported.

This veto never modifies the plane or projects a stale model onto a new frame.
"""
import numpy as np
import cv2


def retain(base,now,analysis):
    if base is now:return True
    surface=analysis.get("surface") or {}
    model=analysis.get("box") or analysis.get("plane")
    if model is not None:
        shape=np.array(model["left"],dtype=float)
    elif surface.get("found"):
        l,t,r,b=surface["roi"]
        shape=np.array([[l,t],[l,b],[r,t],[r,b]],dtype=float)
    else:return True
    h,w=base["disp_q"].shape
    if (shape.ndim!=2 or len(shape)<3 or shape.shape[1]!=2 or
        not np.isfinite(shape).all() or now["disp_q"].shape!=(h,w)):return False
    lo=np.maximum(np.floor(shape.min(0)).astype(int),0)
    hi=np.minimum(np.ceil(shape.max(0)).astype(int)+1,[w,h])
    if min(hi-lo)<3:return False
    # Sample on a bounded regular grid inside the original silhouette.
    jump=max(1,int(max(hi-lo))//100)
    region=np.s_[lo[1]:hi[1]:jump,lo[0]:hi[0]:jump]
    q=base["disp_q"][region].astype(np.int32)
    r=now["disp_q"][region].astype(np.int32)
    mask=np.zeros(q.shape,np.uint8)
    contour=cv2.convexHull(np.rint((shape-lo)/jump).astype(np.int32))
    cv2.fillConvexPoly(mask,contour,1)
    inside=cv2.erode(mask,np.ones((3,3),np.uint8),borderValue=0)>0
    first=inside&((base["conf"][region]&0x12)==2)&(q>0)&(q<6144)
    overlap=first&((now["conf"][region]&0x12)==2)&(r>0)&(r<6144)
    agree=overlap&(np.abs(q-r)<64)
    n=int(agree.sum())
    if n<24 or n*2<=int(first.sum()):return False
    # A tiny surviving patch cannot keep a disappeared target on screen.
    return sum(bool(part.any()) for row in np.array_split(agree,3,axis=0)
             for part in np.array_split(row,3,axis=1))>=4
