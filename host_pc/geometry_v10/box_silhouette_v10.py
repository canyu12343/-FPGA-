"""Two optical silhouettes with independent Q6 support.

Depth controls the search. Greyscale regions can initialize edge locations,
never the measured range, missing samples, pixel confidence or physical size.
"""
import numpy as np,cv2
def proposals(im):
    smooth=cv2.GaussianBlur(im,(9,9),1.85)
    low,centre,high=np.percentile(smooth[::3,::3],[19,50,81])
    pool=[]
    # Search both polarities. A candidate must survive scale changes and
    # agree with the other eye under *measured* Q6 displacement.
    for sign,sigma in [(1,centre-low),(-1,high-centre)]:
        sigma=max(3.,float(sigma))
        for scale in (1.70,2.65,3.95):
            data=smooth>centre+scale*sigma if sign>0 else smooth<centre-scale*sigma
            mask=cv2.morphologyEx(data.astype("u1"),cv2.MORPH_OPEN,np.ones((3,3),"u1"))
            mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((5,5),"u1"))
            cnts,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
            for poly in sorted(cnts,key=cv2.contourArea,reverse=True)[:6]:
                area=cv2.contourArea(poly)
                if not 115<area<.48*im.size:continue
                x,y,w,h=cv2.boundingRect(poly)
                if min(w,h)<7 or min(x,y,320-x-w,240-y-h)<4:continue
                if area<.28*w*h:continue
                hull=cv2.convexHull(poly)
                quality=area/cv2.contourArea(hull)
                if quality<.62:continue
                pool.append(dict(poly=poly,hull=hull,box=np.array([x,y,w,h]),area=area,
                                compact=quality,sign=sign,contrast=scale*sigma,scale=scale))
    return pool

def select(left,right,g,t):
    a=proposals(left)
    if not a:return
    b=proposals(right)
    if not b:return
    d=g/64.
    window=(g>96)&(g<6144)&(t.prediction>1.35)&(t.footprint>0)
    rel=d-t.prediction
    high=window&(rel>max(.175,2.15*t.noise))
    weak=window&(rel>max(.045,.58*t.noise))
    if np.count_nonzero(high)<14:return
    best=None
    for li in a:
        poly=li["poly"][:,0,:].astype(float)*2+.5
        lroi=cv2.fillPoly(np.zeros_like(g,"u1"),[np.rint(poly*(16/3)).astype("i4")],1,shift=4)
        hi=(lroi>0)&high
        n=int(hi.sum())
        if n<max(9,.012*lroi.sum()):continue
        ix=(lroi>0)&weak
        j,i=np.nonzero(ix)
        if len(i)<24:continue
        span=np.ptp(poly,axis=0)
        if np.ptp(i)*3<.48*span[0] or np.ptp(j)*3<.42*span[1]:continue
        # Exclude flat regions that accidentally cover a few high samples.
        occupied=int(((lroi>0)&window).sum())
        gap=float(np.clip(rel[(lroi>0)&window]/max(.12,t.noise),-2.,2.).mean())
        if n<.065*occupied and gap<.22:continue
        if gap<-.30:continue
        depth=float(np.median(d[hi]))
        x,y,w,h=li["box"]
        pref=(1/(1+((2*x+w-320)/202.)**2+((2*y+h-240)/160.)**2))
        A=li["hull"].copy().astype('f')
        A[:,:,0]-=depth*.5
        for ri in b:
            if li["sign"]!=ri["sign"]:continue
            dx,dy,dw,dh=li["box"]-ri["box"]
            if abs(dy+.5*dh)>max(3.,.16*h) or abs(dx+.5*dw-depth*.5)>max(4.,.21*w):continue
            if abs(dw)>.35*w or abs(dh)>.27*h:continue
            inter=cv2.intersectConvexConvex(A,ri["hull"].astype("f"))[0]
            union_area=cv2.contourArea(A)+cv2.contourArea(ri["hull"])-inter
            iou=inter/max(union_area,1.)
            if iou<.65:continue
            agreement=iou*min(li["compact"],ri["compact"])
            score=pref*agreement**2*np.sqrt(n*li["area"])/(1.+.20*abs(li["scale"]-ri["scale"]))
            if best is not None and score<=best[0]:continue
            pts=np.column_stack((3*i,3*j,d[j,i]))
            best=score,li,ri,pts,dict(iou=round(iou,3),compact=round(agreement,3),hits=n,rel=round(gap,3))
    if best is None:return
    return best[1:]
def target(x,dirs):
    p=x["poly"][:,0,:]*2.+.5
    v=p@dirs.T
    # Suppress isolated desk texture. No requirement for a rectangular
    # screen-space crop; the later fit operates in the 3-D table plane.
    return np.percentile(v,1.,axis=0)-1.3

