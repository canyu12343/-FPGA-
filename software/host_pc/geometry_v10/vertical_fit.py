"""Diagnostic vertical registration. Never estimates horizontal depth or mm.

A right-eye row model is fit only to reversible optical correspondences. Four
spatial partitions measure interpolation error and parameter instability. A
passing result is evidence for a remap experiment, never for calibration.
No pixel, feature coordinate or descriptor is returned by inspect().
"""
import cv2
import numpy as np

W,H=640,480
CORNERS=np.array([[1.,x,y] for y in (-1.,1.) for x in (-1.,1.)])
FAIL="insufficient_or_ambiguous_support"

def candidates(a,b):
    """Independently match, track, and round-trip. No hardware disparity prior."""
    if any(t.dtype!=np.uint8 or t.shape!=(H,W) for t in (a,b)):
        raise ValueError("expected 640x480 monochrome uint8")
    a,b=(np.ascontiguousarray(t) for t in (a,b))
    sift=cv2.SIFT_create(nfeatures=1250,contrastThreshold=.022)
    (p,d),(q,e)=[sift.detectAndCompute(t,None) for t in (a,b)]
    if min(len(p),len(q))<24:return None
    bf=cv2.BFMatcher(cv2.NORM_L2)
    def ratio(x,y):
        return {r.queryIdx:r.trainIdx for r,s in bf.knnMatch(x,y,k=2) if r.distance<.72*s.distance}
    c,u=ratio(d,e),ratio(e,d)
    pts=[]
    seen=set()
    for i,j in c.items():
        if u.get(j)!=i:continue
        cell=tuple(int(x/2) for x in (*p[i].pt,*q[j].pt))
        if cell in seen:continue
        seen.add(cell)
        pts.append((p[i].pt,q[j].pt))
    if len(pts)<24:return None
    x,y=[np.ascontiguousarray(t,dtype=np.float32) for t in np.array(pts).transpose(1,0,2)]
    def flow(a,b,x,y):
        v,s,_=cv2.calcOpticalFlowPyrLK(a,b,x,y.copy(),winSize=(13,13),maxLevel=0,
            criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,25,.002),
            flags=cv2.OPTFLOW_USE_INITIAL_FLOW,minEigThreshold=.0001)
        return v,s.ravel()!=0
    z,s=flow(a,b,x,y)
    back,t=flow(b,a,z,x)
    valid=s&t&(np.linalg.norm(back-x,axis=1)<.45)&(np.linalg.norm(z-y,axis=1)<2.)
    for v in (x,y,z):
        valid&=((v>=10)&(v<(W-10,H-10))).all(axis=1)
    if valid.sum()<24:return None
    return x[valid].astype(float),z[valid].astype(float)

def system(left,right):
    if left.ndim!=2 or left.shape[1]!=2 or left.shape!=right.shape or not (
        np.isfinite(left).all() and np.isfinite(right).all()):
        raise ValueError("invalid observations")
    x,y=right.T
    cell=(x*6/W).astype(int)+6*(y*4/H).astype(int)
    fold=(cell%6)%2+2*((cell//6)%2)
    b=np.stack((np.ones_like(x),x/320.-1.,y/240.-1.),axis=1)
    return b,left[:,1]-y,cell,fold

def solve(b,v,c):
    if len(v)<18 or np.linalg.cond(b)>16.:return None
    # Avoid allowing a single textured patch to dominate the camera model.
    scale=1./np.sqrt(np.maximum(1.,np.bincount(c)[c]))
    val=np.array([np.median(v),0.,0.])
    for _ in range(10):
        w=np.sqrt(scale*np.minimum(1.,.25/np.maximum(1.e-8,abs(b@val-v))))
        val=np.linalg.lstsq(w[:,None]*b,w*v,rcond=None)[0]
    return val

def stats(z):
    return [round(float(k),5) for k in np.quantile(z,[.1,.5,.9])]

def fit(left,right):
    b,v,c,fold=system(left,right)
    hist=np.bincount(c,minlength=24)
    ret=dict(usable=False,fit_allowed=False,reason=FAIL,points=len(c),
             cells=int(np.sum(hist>=3)),metric=False)
    if len(c)<40:return ret
    ret.update(dy=stats(v),raw_abs=stats(abs(v)),positive_pct=round(float(100*np.mean(left[:,0]>right[:,0])),3))
    valid=hist>=3
    if valid.sum()<8 or np.count_nonzero(valid.reshape(4,6).any(axis=0))<4 or \
            np.count_nonzero(valid.reshape(4,6).any(axis=1))<3:return ret
    params=solve(b,v,c)
    if params is None:return ret
    err=np.empty_like(v)
    preds=[]
    for i in range(4):
        test=fold==i
        if test.sum()<4:return ret
        a=solve(b[~test],v[~test],c[~test])
        if a is None:return ret
        err[test]=v[test]-b[test]@a
        preds.append(a)
    maxstep=float(np.max(abs(CORNERS@params)))
    unstable=float(np.max(abs((np.array(preds)-params)@CORNERS.T)))
    # This estimates the vertical remap residual at held-out feature sites,
    # without a second correspondence search to move difficult sites.
    ret.update(usable=True,reason="candidate_only",coefficients=params.tolist(),
               held_abs=stats(abs(err)),held_over_one=round(float(np.mean(abs(err)>1.)),5),
               peak_px=maxstep,corner_disagreement=unstable)
    if ret["positive_pct"]<90.:ret["reason"]="eye_order_or_correspondence"
    elif maxstep>4. or abs(params[2])>2.:ret["reason"]="outside_envelope"
    elif unstable>.55:ret["reason"]="spatial_instability"
    elif ret["held_abs"][2]>.65:ret["reason"]="nonlinear_or_uncertain"
    elif ret["raw_abs"][2]<.40:ret["reason"]="already_aligned"
    elif ret["held_abs"][2]>.60*ret["raw_abs"][2]:ret["reason"]="insufficient_gain"
    else:ret["fit_allowed"]=True
    return ret

def inspect(a,b):
    p=candidates(a,b)
    if p is None:return dict(usable=False,fit_allowed=False,points=0,metric=False,reason=FAIL)
    return fit(*p)

def inverse_y(x,y,coeff):
    # y_l = y_r + c0 + c1 * (x_r/320 - 1) + c2 * (y_r/240 - 1).
    a=np.asarray(coeff,float)
    if a.shape!=(3,) or not np.isfinite(a).all() or np.max(abs(CORNERS@a))>4. or abs(a[2])>2.:
        raise ValueError("outside diagnostic envelope")
    return (y-a[0]-a[1]*(x/320.-1.)+a[2])/(1.+a[2]/240.)

def nodes(coeff):
    # Right vertical displacement only, absolute Q12.4 coordinates at
    # 16-pixel grid nodes. Left eye and both horizontal axes stay unchanged.
    y,x=np.mgrid[:H+1:16,:W+1:16]
    return np.stack((x*16,y*16,x*16,np.rint(inverse_y(x,y,coeff)*16)),axis=2).astype("<i2")

def chart_inverse(right,coeff):
    """Synthetic oracle for Q4 nodes, two rounds including bilinear luma.

    Return validity separately. Rebaking the input omits the actual remap
    border metadata. Restrict comparisons to the interior of a test chart.
    """
    if right.dtype!=np.uint8 or right.shape!=(H,W):raise ValueError("shape")
    grid=nodes(coeff)[:,:,3].astype("i4")
    y,x=np.mgrid[:H,:W].astype("i4")
    j,b=np.divmod(y,16)
    i,a=np.divmod(x,16)
    upper=grid[j,i]*(16-a)+grid[j,i+1]*a
    lower=grid[j+1,i]*(16-a)+grid[j+1,i+1]*a
    k,w=np.divmod(((16-b)*upper+b*lower+128)//256,16)
    ok=(k>=0)&(k<H-1)&(x<W-1)
    k=k.clip(0,H-2)
    r=(right[k,x]*(16-w)+right[k+1,x]*w+8)//16
    return np.where(ok,r,0).astype('u1'),ok
