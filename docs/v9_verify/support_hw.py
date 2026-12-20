"""Purely integer candidate: same-raster, confidence-aware support plane + object ROI.

This is a VGA model. Only measured Q6 samples can contribute to the area or XYZ.
Calibration affects the projection after labelling. None of the candidate selection
code accepts a scene identifier, distance, box size, annotations or image template.
"""
from workstation_depth_v9 import np,cv2
from functools import lru_cache


@lru_cache(None)
def layout():
    v,u=np.mgrid[:6,:8]
    yy=32+64*v
    xx=96+64*u
    # origin, other horizontal point, other vertical point. Rectangles
    # are 256 wide and 128 or 256 high. Both slopes have a common /256.
    tri=[]
    for a,b in [(0,4),(1,5),(2,4),(3,5)]:
        for left in range(4):
            for y in (a,b):
                for x in (left,left+4):
                    tri.append((8*y+x,8*y+(x^4),8*(a+b-y)+x,256//((b-a)*64)))
    return xx.ravel().astype("i4"),yy.ravel().astype("i4"),np.asarray(tri,"i4").T


def fit(q,confidence):
    if q.shape!=(480,640) or q.dtype!="u2" or confidence.shape!=q.shape or confidence.dtype!="u1":
        raise ValueError("VGA Q6 required")
    x,y,(o,h,v,step)=layout()
    z=q[y,x].astype("i4")
    trusted=(z>=128)&(z<=6080)&((confidence[y,x]&18)==2)
    gx=(z[h]-z[o])*np.sign(x[h]-x[o])
    gy=(z[v]-z[o])*np.sign(y[v]-y[o])*step
    c=256*z[o]-x[o]*gx-y[o]*gy
    ctr=(c+320*gx+240*gy+128)>>8
    ok=trusted[h]&trusted[o]&trusted[v]&(ctr>=128)&(ctr<=6080)&(gy>0)&(ctr<=gy*16)&(gy<ctr*12)&(2*abs(gx)<=gy)
    residual=np.abs(((c[:,None]+gx[:,None]*x+gy[:,None]*y+128)>>8)-z)
    tol=np.clip(gy[:,None]>>6,8,48)
    inlier=trusted&(residual<tol)
    broad=(inlier[:,x<288].sum(axis=1)>=4)&(inlier[:,x>=352].sum(axis=1)>=4)&(
        inlier[:,y>=288].sum(axis=1)>=6)&(inlier[:,:24].sum(axis=1)>=3)&(inlier.sum(axis=1)>=18)
    score=((1+(residual*2<tol).astype("i4")+(residual*4<tol).astype("i4"))*inlier*(1+(y>=288).astype("i4"))).sum(axis=1)*(ok&broad)
    k=int(score.argmax())
    return dict(code=k,score=int(score[k]),accepted=bool(score[k]),gx=int(gx[k]),gy=int(gy[k]),c=int(c[k]),
                inliers=int(inlier[k].sum()),samples=int(trusted.sum()))


def gates(q,confidence,p):
    x=np.arange(1,640,2,dtype="i4")
    y=np.arange(1,480,2,dtype="i4")[:,None]
    pred=(p["c"]+p["gx"]*x+p["gy"]*y+128)>>8
    m=q[1::2,1::2]
    safe=(m>=254)&(m<=6080)&((confidence[1::2,1::2]&18)==2)
    delta=m-pred
    ctr=(p["c"]+320*p["gx"]+240*p["gy"]+128)>>8
    # Reject far-background bands and disparities incompatible with the desk.
    fg=p["accepted"]&safe&(pred>=16)&(delta>max(6,p["gy"]>>6))&(delta<(p["gy"]+(ctr>>1)))
    return m,fg,delta


def filtered(fg,threshold=13):
    votes=cv2.boxFilter(fg.astype("u1"),cv2.CV_16U,(5,5),normalize=False,borderType=cv2.BORDER_CONSTANT)
    def stage(a,n,op):
        v=cv2.boxFilter(a.astype("u1"),cv2.CV_16U,(n,n),normalize=False,borderType=cv2.BORDER_CONSTANT)
        return v>=op
    # Open (3) / close (5), zero padding at every intermediate step.
    return stage(stage(stage(stage(votes>=threshold,3,9),3,1),5,1),5,25)


def objects(mask,q,minimum=16,measured=None):
    # Label allocation happens if there is no immediate left or upper label.
    starts=mask.copy()
    starts[1:]&=~mask[:-1]
    starts[:,1:]&=~mask[:,:-1]
    labels=int(starts.sum())
    n,t,st,_=cv2.connectedComponentsWithStatsWithAlgorithm(
        mask.astype("u1"),4,cv2.CV_32S,cv2.CCL_SAUF)
    if measured is not None:
        measured=mask&measured
        counts=np.bincount(t[measured],minlength=n)
    else:counts=st[:,4]
    ids=1+np.flatnonzero(counts[1:]>=minimum)
    order=np.argsort(-counts[ids],kind="stable")
    rows=[]
    for i in ids[order[:4]]:
        x,y,w,h=map(int,st[i,:4])
        m=t[y:y+h,x:x+w]==i
        if measured is not None:m&=measured[y:y+h,x:x+w]
        v,u=np.nonzero(m)
        sd=int(q[y+v,x+u].sum())
        size=len(v)
        rows.append([x,y,x+w-1,y+h-1,size,int(u.sum()+x*size),int(v.sum()+y*size),sd])
    return dict(total=int(mask.sum()),payload=int(mask.sum() if measured is None else measured.sum()),
                labels=labels,overflow=labels>255,rows=rows)


def bounds(o):
    for k,r in enumerate(o["rows"]):
        x,y,x1,y1,n,_,_,_=r
        w=x1-x+1
        h=y1-y+1
        if (n>=48 and min(w,h)>=4 and x>=1 and y>=1 and x1<319 and y1<239 and
                n<38400 and 8*n>=w*h):return k
    return None


def candidate(q,conf,threshold=13):
    p=fit(q,conf)
    m,fg,e=gates(q,conf,p)
    f=filtered(fg,threshold)
    o=objects(f,m,measured=fg)
    return dict(plane=p,ccl=o,rank=None if o["overflow"] else bounds(o))


def control(q):
    o=objects((q>=64)&(q<=6080),q)
    return dict(ccl=o,rank=None if o["overflow"] or not o["rows"] else 0)

