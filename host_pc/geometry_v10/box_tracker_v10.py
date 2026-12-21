"""Current-frame geometry. The warm start is a proposal, never a rendered result."""
from concurrent.futures import ThreadPoolExecutor
import cv2,numpy as np
from . import box_reconstruct_v10 as rebuild,box_face_v10 as core

def hint(f):
    if f is None or f.get('clipped') or f['n']<130 or f['edges'].count(2)<2:return None
    n=np.asarray(f['axis'],float)
    poly=np.asarray(f['poly'],float)
    V=np.asarray(f["corners"],float)
    if not np.all(np.isfinite(n)) or np.any(V[:,2]<core.F_NOMINAL/96):return None
    c=n@V[0]
    if c<.05:return None
    p=np.array([n[0],n[1],core.F_NOMINAL*n[2]-320*n[0]-240*n[1]])/c
    return poly,p,int(f['n']),float(f['disp'])

def associate(g,h):
    # Coordinates are selected anew. No previous disparity values or contour
    # extents can be emitted in the absence of current support.
    poly,p,n,d0=h
    ii,jj,d=core.samples(g)
    if len(d)<100:return
    x=ii*3;y=jj*3
    region=np.zeros(g.shape,'u1')
    cv2.fillConvexPoly(region,np.rint(poly/3.).astype('i4'),1)
    residual=d-(p[0]*x+p[1]*y+p[2])
    seed=(region[jj,ii]!=0)&(np.abs(residual)<max(1.05,.025*d0))
    if seed.sum()<max(92,.53*n):return
    shift=float(np.median(residual[seed]))
    if abs(shift)>.75:return
    mask=seed&(np.abs(residual-shift)<max(.64,.016*d0))
    if mask.sum()<max(85,.44*n):return
    p=core.plane_fit(x,y,d,mask)
    if p is None or not np.all(np.isfinite(p)):return
    # Reject a smaller patch masking an old pose.
    if np.any(np.ptp(np.stack((x[mask],y[mask]),1),axis=0)<np.ptp(poly,axis=0)*.60):return
    num=int(mask.sum());area=max(1.,cv2.contourArea(poly.astype('f')))
    active=np.zeros_like(region)
    active[jj[mask],ii[mask]]=1
    coverage=cv2.dilate(active,np.ones((9,9),'u1'))
    measured=float(np.count_nonzero(region&coverage)/max(1,region.sum()))
    proposal=dict(mask=mask,p=p,samples=num,score=num*measured,coverage=measured,ratio=9*num/area)
    return np.column_stack((x,y,d)),[proposal]

def stable(previous,f):
    if f is None or f['clipped'] or f['edges'].count(2)<2:return False
    p=previous[0];q=np.asarray(f['poly'])
    # In-plane axis order may flip on nearly square projections.
    dif=np.linalg.norm(p[:,None]-q[None],axis=2)
    return (max(float(dif.min(0).max()),float(dif.min(1).max()))<=np.clip(.13*np.linalg.norm(np.ptp(p,axis=0)),8,28)
            and f["n"]>=previous[2]*.56 and abs(f["disp"]-previous[3])<1.75)

class Tracker:
    def __init__(self,parallel=True):
        self.pool=ThreadPoolExecutor(max_workers=2,thread_name_prefix="box_edge") if parallel else None
        self.reset()
    def reset(self):
        self.previous=None
        self.key=None
        self.since=0
        self.route='search'
    def close(self):
        if self.pool:self.pool.shutdown(wait=True,cancel_futures=True)
        self.pool=None
        self.reset()
    def predict(self,g,left,right,epoch,tick,seq):
        if g.shape!=(160,214) or g.dtype!=np.uint16 or any(a.shape!=(240,320) or a.dtype!=np.uint8 for a in (left,right)):
            self.reset()
            raise ValueError('expected VGA grid and a matched thumbnail pair')
        k=(int(epoch),int(tick),int(seq))
        if self.key:
            delta=(k[2]-self.key[2])&0xffffffff
            dt=(k[1]-self.key[1])&0xffffffffffffffff
            if self.key[0]!=k[0] or not (0<delta<=6 and 0<dt<=6480000):self.reset()
        self.key=k
        if np.count_nonzero(g)<110:
            self.reset()
            return
        workers=[self.pool.submit(core.lines_of,a) for a in (left,right)] if self.pool else None
        try:
            g2=rebuild.remove_backdrop(g)
            candidate=None
            if self.previous is not None and self.since<7:
                candidate=associate(g2,self.previous)
            if candidate is not None:
                f=rebuild.solve(core.analyze(g2,left,right,candidate,workers),g2,left,right)
                if stable(self.previous,f):
                    self.previous=hint(f)
                    self.since+=1;self.route='tracked'
                    return f
            f=rebuild.solve(core.analyze(g2,left,right,None,workers),g2,left,right)
            self.previous=hint(f)
            self.since=0;self.route='search'
            return f
        finally:
            # Never allow asynchronous workers to retain expired camera frames.
            if workers:
                for w in workers:w.result()

