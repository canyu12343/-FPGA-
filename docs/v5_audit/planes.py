"""Experimental plane-constrained box estimator. Only camera parameters, stereo and estimated disparity enter fit."""
from sweep import *
from scipy import ndimage as ndi
def fit(l,r,q,debug=False):
    H,W=q.shape
    fx=W*586/640
    yy,xx=np.indices(q.shape)
    rays=np.stack(((xx-W/2)/fx,(yy-H/2)/fx,np.ones_like(xx)),axis=2)
    valid=(q>0)&(q!=65535)
    pts,_=h.disparity_q4_to_pointcloud(np.where(valid,q/4.,65535),l,fx,fx,W/2,H/2,30,z_min_mm=250,z_max_mm=3500)
    p,_,_=h.estimate_blind_metrology_params(pts,fx,30)
    n,d,_=h.ransac_fit_plane(pts,iters=300,dist_thresh_mm=p,seed=2026)
    nz=rays@n
    dh=np.where(valid,d+nz*fx*30/np.maximum(q/64.,.1),0)
    dh=np.clip(dh,-200,500)
    b=cv2.GaussianBlur(dh,(9,9),2)
    sig=1.4826*np.median(abs(b[b<0]))
    area=(b>max(12.,sig*3.5))
    area[:8,:]=area[-8:,:]=area[:,:8]=area[:,-8:]=False
    k,lb,stats,c=cv2.connectedComponentsWithStats(area.astype('uint8'),8)
    if k<2:return np.full(4,np.nan)
    mask=lb==1+np.argmax(stats[1:,4])
    rad=cv2.distanceTransform(mask.astype('uint8'),cv2.DIST_L2,5)
    inside=(rad>rad.max()*.42)&valid
    if inside.sum()<40:return np.full(4,np.nan)
    height=np.median(dh[inside])
    if debug:print('plane',n,d,'sig',sig,'rad',rad.max(),'h',np.round(np.percentile(dh[inside],[10,25,50,75,90]),3))
    ex=np.cross(n,[1,0,0])
    ex/=np.linalg.norm(ex)
    ey=np.cross(n,ex)
    def unproject(mask,height):
        P=rays[mask]*((height-d)/nz[mask])[:,None]
        return np.column_stack((P@ex,P@ey))
    mask2=(b>height*.68)&mask
    P=unproject(mask2,height)
    if len(P)<32:return np.full(4,np.nan)
    rect=cv2.minAreaRect(P.astype('f'))
    th=np.deg2rad(rect[2])
    E=np.array([[np.cos(th),-np.sin(th)],[np.sin(th),np.cos(th)]])
    st=P@E
    lo,hi=np.percentile(st,[1,99],axis=0)
    cen=(hi+lo)/2
    size=(hi-lo)/.98
    if debug:print('size',size,th)
    if height<=0:return np.full(4,np.nan)
    from outline import edgefit
    size=edgefit(l,r,n,d,height,ex,ey,cen,size,E,fx,debug)
    return np.array([max(size),min(size),height,size.prod()*height])
def evaluate(z,box,pred):
    err=abs(pred/np.r_[box,np.prod(box)]-1)*100
    print(z,*np.round(err,4),int(np.all(err<{500:1,1000:1.5,2000:2,3000:3}[z])),flush=True)
if __name__=='__main__':
    for z in [500,1000,2000,3000]:
        l,r,gt,*_=render(z,1280)
        q=np.load(OUT/f'ncc11log_{z}.npy')
        pred=fit(l,r,q,True)
        evaluate(z,[180,120,80],pred)


