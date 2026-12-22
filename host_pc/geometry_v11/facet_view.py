"""Rendering of a single, matched exposure. Measured cloud and fitted edges stay distinct."""
import numpy as np
import cv2
from udp_contest_v9 import reliable
from . import measure
from .panels import need

LINE=(74,242,201)
BACK=(247,185,79)


def edges(image,uv,visibility):
    uv=np.asarray(uv,float)
    for a,b in measure.EDGES:
        start,end=uv[[a,b]]
        hidden=not visibility[(a,b)]
        if hidden:
            n=max(1,int(np.linalg.norm(end-start)/9))
            segments=[(i/n,(i+.48)/n) for i in range(n)]
        else:segments=[(0.,1.)]
        for lo,hi in segments:
            p,q=np.rint(start+np.array([[lo],[hi]])*(end-start)).astype("i")
            if not hidden:cv2.line(image,p,q,(0,32,38),3,cv2.LINE_AA)
            cv2.line(image,p,q,BACK if hidden else LINE,1 if hidden else 2,cv2.LINE_AA)
    for xy in np.rint(uv).astype("i"):
        cv2.circle(image,xy,3,(235,253,250),-1,cv2.LINE_AA)


def visible(corners,origin):
    center=corners.mean(0)
    dirs=corners[[1,2,4]]-corners[0]
    masks=[]
    for bit,axis in zip((1,2,4),dirs,strict=True):
        for side in (0,bit):
            offset=axis*(.5 if side else -.5)
            if offset@(origin-center-offset)>0:masks.append((bit,side))
    return {(a,b):any((a&bit)==side==(b&bit) for bit,side in masks) for a,b in measure.EDGES}


def registered(data,cam,box,eye):
    img=cv2.cvtColor(data[eye],cv2.COLOR_GRAY2RGB)
    if box:
        uv=np.array(box[("left","right")[eye]])
        corners=np.asarray(box["corners"])
        edges(img,uv,visible(corners,[cam["baseline_mm"]*eye,0.,0.]))
    return img


def points(data,cam,box):
    left,_,q,c=data
    # Rectangular context, not a proximity filter around the fitted faces.
    h,w=q.shape
    x0,y0,x1,y1=0,0,w,h
    if box:
        uv=np.asarray(box["left"])
        margin=np.ptp(uv,axis=0)*.15+8
        x0,y0=np.floor(np.maximum(0,uv.min(0)-margin)).astype(int)
        x1,y1=np.ceil(np.minimum([w,h],uv.max(0)+margin)).astype(int)
    roi=np.s_[y0:y1,x0:x1]
    valid=reliable(q[roi],c[roi])&(q[roi]/64.>cam["d_cx"])
    y,x=np.nonzero(valid)
    x+=x0; y+=y0
    z=cam["fx"]*cam["baseline_mm"]/(q[y,x]/64.-cam["d_cx"])
    xyz=np.column_stack(((x-cam["cx"])*z/cam["fx"],(y-cam["cy"])*z/cam["fy"],z))
    return xyz,left[y,x]


def cloud(data,cam,box,turn=-.53,pitch=.25,zoom=1.):
    im=np.empty((480,640,3),"u1")
    im[:]=(12,25,36)
    xyz,shade=points(data,cam,box)
    if not len(xyz):return im,0
    co,si=np.cos(turn),np.sin(turn)
    cp,sp=np.cos(pitch),np.sin(pitch)
    R=np.array([[co,0.,si],[sp*si,cp,-sp*co],[-cp*si,sp,cp*co]])
    if box:
        corners=np.array(box["corners"])
        mid=corners.mean(0)
        v=(corners-mid)@R.T
        scale=min(510./max(1.,np.ptp(v[:,0])),355./max(1.,np.ptp(v[:,1])))
    else:
        mid=np.median(xyz,axis=0)
        scale=430./max(1.,np.percentile(np.linalg.norm(xyz-mid,axis=1),80))
    need(.4<=zoom<=4. and np.isfinite([turn,pitch]).all(),"invalid_view")
    scale*=zoom
    plane=(xyz-mid)@R.T
    uv=np.rint(plane[:,:2]*scale+[320.,240.]).astype("i")
    sel=(uv[:,0]>=0)&(uv[:,0]<640)&(uv[:,1]>=0)&(uv[:,1]<480)
    if np.any(sel):
        x,y=uv[sel].T
        col=shade[sel].astype(float)
        z=plane[sel,2]
        # Each point uses a hardware Q6 sample. Stable z-buffer, no splatting or filled faces.
        nearest=np.full(im.shape[:2],np.inf)
        np.minimum.at(nearest,(y,x),z)
        keep=z==nearest[y,x]
        lum=col[keep,None]/255.
        color=lum*[150.,162.,143.]+[54.,78.,97.]
        im[y[keep],x[keep]]=color.astype("u1")
    if box:
        edges(im,v[:,:2]*scale+[320.,240.],visible(corners,mid-1.e6*R[2]))
    return im,int(len(xyz))
