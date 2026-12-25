"""Independent support check using only reliable, unfilled Q6.

A support is fitted on one set of image blocks. Distinct held-back blocks
check the geometry. The procedure never supplies an estimated depth at an
invalid pixel, and is not itself an object detector.
"""
from contest_locator_v9 import plane,mad,np,cv2,reliable
from silhouette_seed_v10 import need,FAIL

def rays(cam,x,y):
    return np.column_stack(((x-cam["cx"])/cam["fx"],(y-cam["cy"])/cam["fy"],np.ones(len(y))))

def angle(a,b):
    return float(np.degrees(np.arctan2(np.linalg.norm(np.cross(a,b)),a@b)))

def coordinates(q,c,cam,step=3):
    h,w=q.shape
    fb=cam["fx"]*cam["baseline_mm"]
    y,x=np.mgrid[1:h:step,1:w:step]
    x=x.ravel()
    y=y.ravel()
    code=q[y,x]
    d=code/64.-cam["d_cx"]
    use=reliable(code,c[y,x])&(d>fb/9000.)&(d<fb/135.)
    d,x,y=d[use],x[use],y[use]
    need(len(x)>400,"no_support")
    groups=x//16+((w+15)//16)*(y//16)
    return rays(cam,x,y),d,x,y,groups

def refine(q,c,cam,seed):
    p0,sigma,far,count,b=seed
    fb=cam["fx"]*cam["baseline_mm"]
    h,w=q.shape
    A,d,x,y,idx=coordinates(q,c,cam)
    # Use disjoint tiles for the additional fit and the subsequent check.
    # The initial coarse estimate itself can have seen points in either set.
    hold=((x//16+3*(y//16))%5)==1
    initial=np.clip(.008*d,.10,.36)
    keep=(~hold)&(abs(d-A@p0)<initial)
    need(keep.sum()>=400,"unsupported_seed")
    a,t,sector=A[keep],d[keep],idx[keep]
    count=np.bincount(sector)
    wt=np.minimum(1.,16./count[sector])
    p=p0.copy()
    for i in range(7):
        r=t-a@p
        sd=max(mad(r),1./64.)
        cutoff=min(.36,max(3.8*sd,.06))
        u=wt*np.maximum(1.-(r/cutoff)**2,0.)**2
        G=a.T*u
        info=G@a
        v=np.linalg.solve(info,G@t)
        change=max(abs(v-p))
        p=v
        if change<.00002:break
    norm=np.linalg.norm(p)
    n=-p/norm
    turn=angle(n,-p0/np.linalg.norm(p0))
    need(turn<=1.5 and np.isfinite(v).all() and -n[1]>.12 and -n[2]>.04 and abs(n[0])<.55,
         "support_disagrees")
    err=d-A@p
    ok=hold&(abs(err)<initial)
    need(ok.sum()>=100 and np.ptp(x[ok])>.42*w and np.ptp(y[ok])>.19*h and
         np.unique(idx[ok]).size>=10 and np.count_nonzero(ok&(y>=.55*h))>=25,"no_validation")
    need(np.count_nonzero(ok)>=.88*np.count_nonzero(hold&(abs(d-A@p0)<initial)),"lost_support")
    check=err[ok]
    noise=max(mad(check),1./64.)
    need(abs(np.median(check))<=max(noise,sd),"holdout_bias")
    scores=(a*u[:,None])*(t-a@p)[:,None]
    E=np.zeros((count.size,3))
    np.add.at(E,sector,scores)
    G=np.linalg.inv(info)
    J=(np.eye(3)-np.outer(n,n))/norm
    degree=float(np.degrees(np.linalg.norm(J@G@E.T)))
    return dict(p=p.tolist(),n=n.tolist(),b=float(fb/norm),shift_deg=turn,
                sigma_px=float(max(noise,sd)),checked=int(len(check)),sigma_angle_deg=degree,
                held_median_px=float(np.median(check)),iterations=i+1)

def raised(q,c,cam,p,sigma):
    """Raw point mask above support. Excludes isolated outliers and holes."""
    h,w=q.shape
    yy,xx=np.ogrid[:h,:w]
    flat=p[0]*(xx-cam["cx"])/cam["fx"]+p[1]*(yy-cam["cy"])/cam["fy"]+p[2]
    fb=cam["fx"]*cam["baseline_mm"]
    d=q/64.-cam["d_cx"]
    used=reliable(q,c)&(d>fb/4500.)&(d<fb/135.)&(flat>fb/9000.)
    mask=used & ((d-flat)>max(1./32.,3.5*sigma))
    support=cv2.boxFilter(mask.astype("u1"),cv2.CV_16U,(5,5),normalize=False,borderType=cv2.BORDER_CONSTANT)
    return mask&(support>=6)
