"""Binocular support test for a current-frame location candidate.

Warp the right eye by the *observed* desk disparity, including principal
point offset. Compare residual horizontal motion in the candidate and its
local annulus. A textureless disparity streak cannot reject a flat desk.
This is a location check, never a source of metric points.
"""
import numpy as np
import cv2
from udp_contest_v9 import reliable
from contest_locator_v9 import mad


def motion(A,B,mask,sigma=1.):
    """Estimate shift after removing local gain, exposure and vertical offset."""
    yy,xx=np.nonzero(mask)
    if len(xx)<70:raise ValueError("few_optical_sites")
    avg=(A+B)*.5
    dx=cv2.Sobel(avg,-1,1,0,ksize=3,scale=.125)
    dy=cv2.Sobel(avg,-1,0,1,ksize=3,scale=.125)
    power=dx[yy,xx]**2+dy[yy,xx]**2
    minimum=max((1.2/sigma)**2,.018*float(np.quantile(power,.97)))
    good=np.flatnonzero(power>minimum)
    if len(good)<32:raise ValueError("low_optical_contrast")
    # Avoid treating n overlapping pixels as n independent observations.
    if len(good)>1800:good=good[np.linspace(0,len(good)-1,1800,dtype=int)]
    y,x=yy[good],xx[good]
    v=(A[y,x]-B[y,x]).astype(float)
    level=avg[y,x]
    m=float(np.std(level))
    F=np.column_stack((-dx[y,x],dy[y,x],np.ones(len(v)),(level-np.mean(level))/max(1.,m)))
    ridge=np.diag([1.,1.,.1,.01])
    if np.mean(F[:,0]**2)<(1./sigma)**2:raise ValueError("no_horizontal_edges")
    w=np.ones(len(v))
    for k in range(3):
        at=F.T*w
        cov=np.linalg.inv(at@F+ridge)
        shift=cov@(at@v)
        e=v-F@shift
        sd=max(.6,mad(e))
        w=1./np.sqrt(1.+(e/(sd*2.5))**2)
    # Cluster the influence function by disjoint patches. It includes the
    # effect of vertical shift and change of exposure on horizontal residual.
    width=max(5,int(round(4*sigma)))
    blocks=(x//width)+(A.shape[1]//width+1)*(y//width)
    influence=cov[0]@at
    by_block=np.bincount(blocks,weights=influence*e)
    info=np.bincount(blocks,weights=(influence**2))
    n_eff=float(info.sum()**2/max(1.e-20,info@info))
    err=float(np.sqrt(by_block@by_block+sd*sd*(influence@influence)))
    return dict(dx=float(shift[0]),dy=float(shift[1]),error=err,spread=sd,
                contrast=m,blocks=n_eff,n=len(v),gain=float(shift[3])/max(m,1.))


def observe(pair,q,c,cam,p,sigma,box,*,silhouette=None):
    """Statistics for the zero-height null. Inputs use full-resolution coordinates."""
    x0,y0,x1,y1=map(int,box)
    h,w=q.shape
    fx,fy,cx,cy,B,dc=(float(cam[k]) for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    if not (0<=x0<x1<w and 0<=y0<y1<h):raise ValueError("invalid_extent")
    a,b=max(0,x0-40),max(0,y0-40)
    sl=np.s_[b:min(h,y1+41),a:min(w,x1+41)]
    y,x=np.ogrid[sl]
    u=(x.astype("f")-cx)/fx
    v=(y.astype("f")-cy)/fy
    table=u*np.float32(p[0])+v*np.float32(p[1])+np.float32(p[2])
    xr=x.astype("f")-table-np.float32(dc)
    overlap=(xr>=4)&(xr<w-5)&(table>fx*B/9000)&(y>=3)&(y<h-3)
    if silhouette is None:sil=((x>=x0)&(x<=x1)&(y>=y0)&(y<=y1)).astype("u1")
    else:
        sil=np.zeros(table.shape,"u1")
        cv2.fillPoly(sil,[np.rint(silhouette-[a,b]).astype("i")],1)
    shell=cv2.dilate(sil,np.ones((9,9),"u1"))>0
    on=sil>0
    ring=(cv2.dilate(sil,np.ones((67,67),"u1"))>0)&(cv2.dilate(sil,np.ones((25,25),"u1"))==0)
    valid=reliable(q[sl],c[sl])&overlap
    disp=q[sl].astype("f")/64.-np.float32(dc)
    residual=disp-table
    desk=valid&(abs(residual)<=max(4.*sigma,.12))&ring
    if desk.sum()<100:raise ValueError("no_local_desk")
    sites=valid&on&(disp>fx*B/4500.)&(disp<fx*B/135)
    high=sites&(residual>2.5*sigma)
    if sites.sum()<30:raise ValueError("little_depth")
    ref=mad(residual[desk])
    offset=float(np.median(residual[desk]))
    sep=float(np.median(residual[sites]))-offset
    rise=float(np.median(residual[high]))-offset if high.any() else 0.
    left=pair[0][sl].astype("f")
    right=cv2.remap(pair[1].astype("f"),xr,np.broadcast_to(y.astype("f"),xr.shape),
                    cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
    def blur(image,s):return cv2.GaussianBlur(image,(0,0),s)
    # Use the observed Q6 scale to avoid saturation at the edge of a near box.
    sm=max(.9,min(.42*rise,4.))
    base=motion(blur(left,.9),blur(right,.9),desk)
    body=motion(blur(left,sm),blur(right,sm),shell&overlap,sm)
    margin=body["dx"]-base["dx"]
    se=float(np.hypot(body["error"],base["error"]))
    return dict(body=body,outer=base,effect_px=margin,se_px=se,blur=sm,
                rise=rise,sep=sep,sigma=max(sigma,ref),offset=offset,sites=int(sites.sum()),
                support=int(desk.sum()),elevated=int(high.sum()),fraction=float(desk.sum()/max(1,ring.sum())))
