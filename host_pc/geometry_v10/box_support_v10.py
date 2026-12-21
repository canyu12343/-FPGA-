"""Estimate the supporting plane from distributed, *current* Q6 hits.

All coordinates are in VGA pixel/baseline units. A backdrop, shelf, line
of missing measurements or unsupported horizon is not used as the table.
"""
from dataclasses import dataclass
import cv2,numpy as np
from . import box_face_v10 as core
@dataclass(frozen=True)
class Lens:
    """Intrinsics of a rectified pair. No absolute scale is specified here."""
    fx:float=core.F_NOMINAL
    fy:float=core.F_NOMINAL
    cx:float=320.
    cy:float=240.
    dc:float=0.
    def __post_init__(self):
        if not (50<self.fx<5000 and 50<self.fy<5000 and 0<self.cx<640 and 0<self.cy<480
                and abs(self.dc)<30):raise ValueError("invalid VGA rectification")
    @property
    def origin(self):return np.array((self.cx,self.cy))
    @property
    def focal(self):return np.array((self.fx,self.fy))
NOMINAL=Lens()
@dataclass
class Table:
    p:np.ndarray          # disparity in pixels at absolute VGA coordinates
    down:np.ndarray       # oriented unit normal from camera towards plane
    distance:float        # camera-to-table normal distance in baselines
    noise:float           # robust, bounded *inlier* scale in pixels
    coverage:float
    footprint:np.ndarray  # measured hull of table on Q6 lattice
    prediction:np.ndarray # expected disparity of a bare table
    cam:Lens
    def meta(self):
        return dict(plane=self.p.tolist(),down=self.down.tolist(),distance=float(self.distance),
            spread=float(self.noise),coverage=float(self.coverage))
def solve(g,cam=NOMINAL):
    """Stratified margin consensus. No orientation from metadata or labels."""
    if g.dtype!=np.uint16 or g.shape!=(160,214):raise ValueError("expected VGA/3")
    j,i=np.nonzero((g>96)&(g<6144))
    if len(i)<480:return
    # The 2-D disparity plane can be estimated before a scale is known.
    x=i*3;y=j*3;d=g[j,i]/64.
    legal=(x>=d+4)&(x<636)&(y>4)&(y<474)
    outside=legal&(((x-d)<105)|(x>=526)|(y>=393))
    ids=np.flatnonzero(outside)
    if len(ids)<300:return
    # Propose from medians of stratified strips, avoiding arm/box contamination.
    # A line must span several separated rows on both sides of the frame.
    bands=np.minimum(j//10,15)
    cells=(bands+16*(x>=320)).astype(int)
    table=np.zeros((32,3))
    filled=np.zeros(32,bool)
    side=legal&(((x-d)<120)|(x>=509))
    for k in range(32):
        ix=np.flatnonzero(side&(cells==k))
        if len(ix)<13:continue
        table[k]=[np.median(x[ix]),np.median(y[ix]),np.median(d[ix])]
        filled[k]=True
    if not all(filled.reshape(2,16).sum(1)>=4):return
    left=np.flatnonzero(filled[:16])
    right=np.flatnonzero(filled[16:])+16
    # Spread in y supplies an independent tilt instead of assuming a flat horizon.
    def triples(a,b):
        p,q=np.triu_indices(len(a),1)
        span=a[q]-a[p]>=4
        p,q=a[p[span]],a[q[span]]
        stage=np.column_stack((np.repeat(p,len(b)),np.repeat(q,len(b)),np.tile(b,len(p))))
        return stage[::max(1,(len(stage)+104)//105)]
    trip=np.vstack((triples(left,right),triples(right,left)))
    if len(trip)==0:return
    a,b,c=table[trip].transpose(1,0,2)
    z=np.cross(b-a,c-a)
    good=abs(z[:,2])>15000
    if not good.any():return
    z=z[good];a=a[good]
    coeff=-z[:,:2]/z[:,2:]
    p=np.column_stack([coeff,a[:,2]-np.sum(a[:,:2]*coeff,axis=1)])
    uv=p[:,:2]*cam.focal
    center=p@np.array([cam.cx,cam.cy,1.])-cam.dc
    height=np.sqrt(np.sum(uv**2,axis=1)+center**2)
    plausible=(uv[:,1]>.38*height)&(np.abs(uv[:,0])<.55*uv[:,1])&(center>1.25)&(p@np.array([320.,460.,1.])>4.)
    if not plausible.any():return
    p=p[plausible]
    fit=table[filled]
    delta=fit[:,2,None]-fit[:,:2]@p[:,:2].T-p[:,2]
    hit=abs(delta)<1.10
    scores=(hit/(1+(delta/.95)**2)).sum(0)
    k=int(scores.argmax())
    if hit[:,k].sum()<7:return
    pred=p[k]
    X,Y,D=x[ids],y[ids],d[ids]
    for margin in (1.25,.60,.38):
        use=abs(X*pred[0]+Y*pred[1]+pred[2]-D)<margin
        if use.sum()<max(250,len(ids)*.17):return
        pred=core.plane_fit(X,Y,D,use)
        if pred is None:return
    axis=np.array([cam.fx*pred[0],cam.fy*pred[1],pred[0]*cam.cx+pred[1]*cam.cy+pred[2]-cam.dc])
    h=np.linalg.norm(axis)
    if h<1.e-6 or axis[1]<.36*h or abs(axis[0])>.55*axis[1] or axis[2]<1.:return
    residual=d-(x*pred[0]+y*pred[1]+pred[2])
    support=legal&(abs(residual)<.40)
    if support.sum()<max(470,.13*legal.sum()):return
    # Require multiple supported cells on *each* side, not a large far wall.
    L=np.bincount(bands[side&support&(x<320)],minlength=16)>=11
    R=np.bincount(bands[side&support&(x>=320)],minlength=16)>=11
    if min(L.sum(),R.sum())<4 or (L&R).sum()<3 or (L[9:]|R[9:]).sum()<3:return
    sigma=1.4826*float(np.median(abs(residual[support])))
    # Very shallow angles have a steep disparity slope. Pixel footprint
    # contributes uncertainty. Do not relax this for a poorly covered fit.
    slope=float(np.hypot(*pred[:2]))
    allowed=max(.22,1.6*slope) if support.sum()>.34*legal.sum() else .22
    if sigma>min(.36,allowed):return
    support&=abs(residual)<max(.18,3.2*sigma)
    # The measured hull prevents arbitrary extrapolation up a room wall.
    pts=np.column_stack((i[support],j[support])).astype('i4')
    hull=cv2.convexHull(pts)
    if cv2.contourArea(hull)<.135*g.size:return
    valid=cv2.fillConvexPoly(np.zeros_like(g,"u1"),hull,1)
    yy,xx=np.ogrid[:g.shape[0],:g.shape[1]]
    plane=xx*(3*pred[0])+yy*(3*pred[1])+pred[2]
    return Table(pred,axis/h,cam.fx/h,max(.055,sigma),float(support.sum()/max(1,legal.sum())),valid,plane,cam)

def isolate(g,t):
    """ROI morphology affects membership only. Original Q6 codes are returned."""
    measured=(g>96)&(g<6144)
    d=g/64.
    yy,xx=np.ogrid[:g.shape[0],:g.shape[1]]
    ok=measured&(3*xx>d+2)&(t.prediction>1.)&(t.footprint>0)
    residual=d-t.prediction
    eligible=ok&(residual>max(.29,3.8*t.noise))
    if eligible.sum()<42:return np.zeros_like(g)
    core_hits=cv2.boxFilter(eligible.astype('u1'),-1,(5,5),normalize=False)>=4
    strong=(eligible&core_hits).astype('u1')
    mask=cv2.morphologyEx(strong,cv2.MORPH_CLOSE,np.ones((5,5),'u1'))
    n,ids,stats,_=cv2.connectedComponentsWithStats(mask)
    if n<=1:return np.zeros_like(g)
    candidates=[]
    for j in np.argsort(-stats[1:,4])[:8]+1:
        x,y,w,h,size=stats[j]
        if min(w,h)<6 or size<40 or size>.52*g.size:continue
        match=(ids==j)&eligible
        count=int(match.sum())
        if count<35:continue
        md=float(np.median(residual[match]))
        if md<max(.40,4.5*t.noise):continue
        centre=((x+w/2.-106.)/106.)**2+((y+h/2.-80.)/80.)**2
        score=count*(size/(w*h))**.65/(1.+2.1*centre)
        if x<4 or y<3 or x+w>210 or y+h>157:score*=.32
        candidates.append((score,j))
    if not candidates:return np.zeros_like(g)
    selected=ids==max(candidates)[1]
    wide=cv2.dilate(selected.astype('u1'),np.ones((5,5),'u1'))
    return np.where((wide>0)&ok&(residual>max(.22,2.8*t.noise)),g,np.uint16(0))

