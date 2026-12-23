"""A depth discontinuity bisecting an apparent surface is evidence against it.

Compare full-resolution connected ridges, not independent depth outliers.
Also test whether a surface hidden by the proposed transverse edge reappears
past a closer strip. That case has no reliable free transverse boundary.
"""
import numpy as np
import cv2
from .. import panels as p
from ..panels import need


def fence(near,usable,d):
    """Conservative even without any confidence if the layer is coherent."""
    h,w=d.shape
    if min(w,h)<7:return True
    # A sheet has a two-dimensional interior. Do not connect hits on
    # adjacent lines with completely different inverse depths.
    kernel=np.ones((3,3),"u1")
    peak=cv2.dilate(d,kernel)
    valley=cv2.erode(d,kernel)
    good=(near&usable).astype("u1")
    middle=(cv2.erode(near.astype("u1"),kernel)!=0)
    smooth=peak-valley<np.maximum(1.0,.052*d)
    strong=cv2.boxFilter(good,cv2.CV_16U,(3,3),normalize=False)>=6
    mask=(middle&(strong|smooth)).astype("u1")
    if not np.any(mask):return False
    n,_,boxes,_=cv2.connectedComponentsWithStats(cv2.dilate(mask,kernel),connectivity=8)
    wid,high=boxes[1:,[cv2.CC_STAT_WIDTH,cv2.CC_STAT_HEIGHT]].T
    return bool(np.any((wid>=.36*w)|(high>=.36*h)))


def check(data,cam,patch,frame,l,r,top,base):
    q,c=data[2:]
    # Do not assign an image-spanning post or band to a box.
    ys=patch.samples[:,1]
    need(np.mean((ys<=11.)|(ys>=468.))<.025,"open_sensor")
    # Inspect the actual sensor grid; interpolation would fill holes.
    xy=np.array([[l,top],[r,top],[r,base],[l,base]])
    uv=p.project(frame.center+frame.scale*xy@frame.basis.T,cam)
    x0,y0=np.maximum(np.floor(uv.min(0)).astype(int),0)
    x1,y1=np.minimum(np.ceil(uv.max(0)).astype(int),[639,479])
    need(x1-x0>10 and y1-y0>10,"vanishing_plane")
    y,x=np.ogrid[y0:y1+1,x0:x1+1]
    fx=cam["fx"]
    n=patch.normal
    pred=fx*cam["baseline_mm"]/patch.distance*(
        n[0]*(x-cam["cx"])/fx+n[1]*(y-cam["cy"])/cam["fy"]+n[2])+cam["d_cx"]
    rect=np.zeros(pred.shape,"u1")
    cv2.fillConvexPoly(rect,np.rint(uv-[x0,y0]).astype("i4"),1)
    d=q[y,x].astype("f")*(1./64.)
    conf=c[y,x]
    ahead=(rect!=0)&((conf&18)==2)&(d>pred+np.maximum(1.,.083*pred))&(d<96.)
    need(not fence(ahead,(conf&210)==194,d),"crossing_foreground")
    # Probe the extension beyond both ends. A nearer layer followed by
    # the *same* upright face yields two disconnected observations.
    ys=np.arange(1,1+int(np.clip(.8*(r-l),36,128)),2.)
    rows=np.stack((top-ys,base+ys))
    cols=np.linspace(l+.12*(r-l),r-.12*(r-l),23)
    xyz=frame.center+frame.scale*(frame.basis[:,0]*cols[:,None]+
                                  frame.basis[:,1]*rows[:,:,None,None])
    u,v=np.rint(p.project(xyz,cam)).astype(int).transpose(3,0,1,2)
    inside=(u>0)&(u<639)&(v>0)&(v<479)
    u=np.clip(u,0,639)
    v=np.clip(v,0,479)
    d=q[v,u]/64.
    code=c[v,u]
    ok=inside&((code&18)==2)&(d>1.)&(d<96.)
    pred=fx*cam["baseline_mm"]/xyz[:,:,:,2]+cam["d_cx"]
    same=ok&(abs(pred-d)<=np.clip(.024*pred,.36,.74))&((code&211)==195)
    near=ok&(d>pred+np.maximum(1.,.083*pred))
    past=np.cumsum(near,axis=1)>=3
    beyond=np.sum(same&past,axis=1)>=3
    need((beyond.mean(1)<.36).all(),"divided_surface")
