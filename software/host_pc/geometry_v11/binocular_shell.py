"""Single-observation cuboids from two independent closed contours and OSC9.

No background frame, dimensions, user box, scene type or distance hint. Find
both contours before checking depth. A silhouette never suffices for release.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from contest_locator_v9 import mad
from silhouette_seed_v10 import sites,support,check_planes,register,dimensions,box_iou,need
from udp_contest_v9 import reliable
from . import measure as m,direct_box as direct,in_frame_fit as shape,table_native


@dataclass
class Curve:
    path: np.ndarray
    center: np.ndarray
    roi: np.ndarray
    area: float
    signal: float
    quality: float
    sign: int


def region(im,curve):
    h,w=im.shape
    x,y,a,b=cv2.boundingRect(curve)
    if min(x,y,w-x-a,h-y-b)<8 or min(a,b)<9:return
    area=cv2.contourArea(curve)
    if not 80.<area<.56*im.size or area<.4*a*b:return
    hull=cv2.convexHull(curve)
    convex=area/cv2.contourArea(hull)
    if convex<.78:return
    # Reject blobs forming nearly straight line segments.
    box=cv2.minAreaRect(hull)
    if min(box[1])<7. or area<.48*box[1][0]*box[1][1]:return
    path=curve[:,0,:]
    crop=im[y-6:y+b+6,x-6:x+a+6]
    mask=np.zeros(crop.shape,"u1")
    cv2.fillPoly(mask,[path-[x-6,y-6]],1)
    k=np.ones((5,5),"u1")
    core=cv2.erode(mask,k)>0
    around=cv2.dilate(mask,k)==0
    if core.sum()<20:return
    ring=crop[around&(cv2.dilate(mask,k,iterations=3)!=0)]
    inside=crop[core]
    if not len(ring):return
    i,j=np.median(inside),np.median(ring)
    signal=abs(float(i-j))
    snr=signal/max(3.,.5*(mad(inside)+mad(ring)))
    if signal<8. or snr<1.65:return
    moment=cv2.moments(curve)
    center=np.array([moment["m10"],moment["m01"]])/moment["m00"]
    return Curve(path.astype(float),center,np.array([x,y,x+a-1,y+b-1]),area,signal,
                 float(convex*min(12.,snr)),int(np.sign(i-j)))


def curves(eye,desk):
    im=cv2.GaussianBlur(eye,(5,5),.85)
    samples=im[desk].astype(float)
    level,spread=float(np.median(samples)),max(3.,mad(samples))
    otsu,_=cv2.threshold(im,0,255,cv2.THRESH_OTSU)
    levels={int(otsu)}
    for sign in (1,-1):
        extreme=float(np.percentile(im[::2,::2],99.96 if sign>0 else .04))
        if sign*(extreme-level)<10.:continue
        levels.add(int(level+sign*max(9.,3.*spread)))
        levels.add(int(level+(extreme-level)*.42))
    k=np.ones((3,3),"u1")
    acc=[]
    for v in sorted(levels):
        if not 4<=v<=250:continue
        a=cv2.threshold(im,v,255,cv2.THRESH_BINARY if v>=level else cv2.THRESH_BINARY_INV)[1]
        mask=cv2.morphologyEx(a,cv2.MORPH_CLOSE,k)
        contours=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)[0]
        for c in sorted(contours,key=lambda u:len(u),reverse=True)[:12]:
            if len(c)<26:continue
            v=region(im,c)
            if v:acc.append(v)
    acc.sort(key=lambda x:x.quality*np.sqrt(x.area),reverse=True)
    found=[]
    for c in acc:
        if not any(box_iou(c.roi,o.roi)>.80 for o in found):
            found.append(c)
        if len(found)>=8:break
    return found


def relief(item,q,c,table,sigma):
    n,b,axes,(fx,fy,cx,cy,B,dc)=table
    x,y,u,v=item.roi
    local=np.zeros((v-y+1,u-x+1),"u1")
    cv2.fillPoly(local,[(item.path-[x,y]).astype("i")],1)
    size=min(local.shape)
    erode=3 if size>=24 else 2
    local=cv2.erode(local,np.ones((3,3),"u1"),iterations=erode,borderValue=0)
    region=np.s_[y:v+1,x:u+1]
    rows,cols=np.nonzero((local>0)&reliable(q[region],c[region]))
    if len(rows)<24:return
    rows+=y
    cols+=x
    # Height through a calibrated plane is affine *in disparity*. A wall
    # on the far side of the plane cannot raise the foreground criterion.
    reference=-fx*B/b*(n[2]+n[0]*(cols-cx)/fx+n[1]*(rows-cy)/fy)
    depth=q[rows,cols]/64.-dc
    margin=depth-reference
    good=(margin>max(2.5*sigma,.045))&(depth>fx*B/5500)&(depth<fx*B/135)
    active=int(good.sum())
    if active<max(12.,.25*len(cols)):return
    xgrid=(cols[good]-x)*3//(u-x+1)
    ygrid=(rows[good]-y)*3//(v-y+1)
    if len(np.unique(xgrid+3*ygrid))<3:return
    return float(np.median(depth[good]))+dc,active,active/len(cols)


def associate(data,table,sigma):
    left,right,q,c=data
    spots=sites(q,c,table,sigma)
    a,b=[curves(im,desk) for im,desk in zip((left,right),spots,strict=True)]
    need(a and b,"no_contour")
    options=[]
    for item in a:
        evidence=relief(item,q,c,table,sigma)
        if not evidence:continue
        z,n,ratio=evidence
        w,h=item.roi[2:]-item.roi[:2]+1.
        for other in b:
            if item.sign!=other.sign or not .62<item.area/other.area<1.61:continue
            dx,dy=item.center-other.center
            shift=abs(dx-z)
            if dx<=table[3][-1] or abs(dy)>max(2.,.05*h) or shift>max(2.5,.16*z):continue
            score=ratio*np.sqrt(n)*min(item.quality,other.quality)/(1.+abs(dy)+shift)
            options.append((float(score),item,other))
    need(options,"no_stereo_relief")
    options.sort(key=lambda t:-t[0])
    win=options[0]
    for o in options[1:]:
        if box_iou(o[1].roi,win[1].roi)<.50:
            need(o[0]<.65*win[0],"multiple_targets")
    return win[1:]


def seed(data,cam):
    check_planes(data[:2],*data[2:])
    table,sigma,samples=support(*data[2:],cam)
    pair=associate(data,table,sigma)
    edges=[dict(path=v.path) for v in pair]
    p,initial=dimensions(edges,table)
    need(initial["rms_px"]<2.,"inconsistent_tangents")
    return table,sigma,edges,p,dict(samples=int(samples),boxes=[v.roi.tolist() for v in pair],
                                 rms_px=initial["rms_px"],sigma=sigma)


def registered(data,seeded):
    table,sigma,edges,p,info=seeded
    fresh,stats=register(data[:2],*data[2:],table,p,sigma)
    aligned,fit=dimensions(edges,fresh,stats["shift_y_px"])
    need(fit["rms_px"]<2.,"disagree_after_registration")
    return fresh,aligned,stats


def estimate(data,cam,p,table,refine,dy):
    # Metric coordinates. Bits 0, 1, 2 are height and the two base axes.
    from silhouette_seed_v10 import geometry as transform
    center,orientation=transform(p,table)
    vectors=orientation.T*p[3:,None]
    code=direct.CODE[:,[1,2,0]]-[0.,0.,.5]
    box=m.geometry(p[3:],center+code@vectors,cam,center,sensor=data[0].shape[::-1])
    if not refine:
        return dict(box=box,depth_proof=table_native.witness(box,data,cam))
    return polish(data,cam,box,dy)


class Frame(direct.Frame):
    def __init__(self,box,cam,dy):
        super().__init__(box,cam)
        self.dy=dy

    def project(self,p):
        x=super().project(p)
        x["uv"][1,:,1]+=self.dy
        return x


def polish(data,cam,box,dy):
    frame=Frame(box,cam,dy)
    return shape.fit(data,frame,np.zeros(6),"table")
