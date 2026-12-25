"""One-frame box evidence. Deliberately nonmetric on the E89 grid."""
import numpy as np
from . import box_face_v10 as core
from .box_corner_v10 import coords,frame,shifted,F,split_planes
from .box_optics_v10 import refine,contrast
def bounded(uv):
    return (np.isfinite(uv).all() and np.all(uv.min(0)>=[6.,6.]) and np.all(uv.max(0)<=[633.,473.]))
def sample(T,cap):
    return (T[::max(1,(len(T)+cap-1)//cap)]*[1,1,64]).astype(int).tolist()
def stereo_side(h,Q,pts,k,back,length,hint,dual):
    V,n=h["V"],h["n"]
    O,e,m,W=frame(V,k,n)
    if min(O@m,(O-[1.,0.,0.])@m)<.02*O[2]:return
    axis=Q-O
    u,v,t=axis@e,axis@m,axis@n
    sd=max(.075,h["res"]*1.48)
    tol=np.maximum(2.2*Q[:,2]/F,np.abs(float(O@m))*Q[:,2]*sd*2.4/F)
    band=(u>=-.01*W)&(u<=1.01*W)&(t>.09*length)&(t<length+tol)&(abs(v)<tol+.021*t)
    nc=int(band.sum())
    if nc<18:return
    cells=(np.clip(u[band]*5/W,0,4).astype(int)+5*np.clip(t[band]*4/length,0,3).astype(int))
    ncell=np.unique(cells).size
    if ncell<9 or len(set(cells%5))<4 or len(set(cells//5))<3:return
    edge=(band & (t>length*.72))
    far=int(edge.sum())>=4 and np.ptp(u[edge])>.23*W
    end=V[[k,(k+1)%4]]+n*length
    valid=all(bounded(core.image_uv(end,c)) for c in (0,1))
    back=bool(back and far and valid and hint and dual)
    return dict(k=int(k),coverage=round(ncell/20,3),distance=round(float(length),5),n=nc,
                back=back,points=sample(pts[band],850))
def update_face(data,h,pts,Q):
    V,R,n,L=h["V"],h['R'],h['n'],h['dims']
    u=core.image_uv(V);v=core.image_uv(V,True)
    if not np.isfinite(u).all() or np.any(V[:,2]<=F/96.):return False
    X=(Q-V[0])@R
    p=n/float(n@V[0])
    d=pts[:,2];pred=(pts[:,0]-320)*p[0]+(pts[:,1]-240)*p[1]+F*p[2]
    e=abs(d-pred)
    inliers=(((X>=0)&(X<=L)).all(1))&(e<np.maximum(.76,.021*d))
    count=int(np.sum(inliers))
    if count<100 or count<data["n"]*.58:return False
    I=X[inliers]
    cell=np.minimum(np.floor(I/L*[10,6]).astype(int),[9,5])
    coverage=len(set(cell[:,0]+10*cell[:,1]))/60.
    if coverage<.5:return False
    res=float(np.median(e[inliers]))
    if not np.isfinite(res) or res>max(.32,h["res"]*1.5):return False
    side=np.linalg.norm(np.roll(u,-1,axis=0)-u,axis=1)
    front=pts[inliers]
    data.update(poly=u.round(2).tolist(),rpoly=v.round(2).tolist(),corners=V.round(5).tolist(),
        span=(.5*(side[:2]+side[2:])).round(1).tolist(),center=u.mean(0).round(1).tolist(),
        n=count,points=sample(front,2080),disp=round(float(np.median(front[:,2])),3),
        res=round(res,3),coverage=round(coverage,3),edges=h["conf"],ratio=round(float(L[0]/L[1]),4),
        clipped=not(bounded(u) and bounded(v)),f=F)
    return True
def remove_backdrop(grid):
    """Suppress a coherent far sheet only when it reaches three image margins.
    No points are synthesized. A noisy or excessively sloped border falls
    back to the original Q6 set. This is not a table calibration.
    """
    ok=(grid>64)&(grid<6144)
    edge=ok.copy()
    edge[9:-9,14:-11]=False
    j,i=np.nonzero(edge)
    if len(i)<160:return grid
    x=i*3;y=j*3;d=grid[j,i].astype(float)/64.
    side=np.array([x-d<34,x>609,y<24,y>453])
    valid=x>=d
    if (side[:,valid].sum(1)>=22).sum()<3:return grid
    hist=np.bincount(np.floor(d[valid]+.5).astype(int),minlength=97)
    peak=int(np.convolve(hist,[.5,1.,1.,1.,.5],"same").argmax())
    selected=valid&(abs(d-peak)<max(2.,.06*peak))
    if selected.sum()<len(d)*.53:return grid
    p=core.plane_fit(x,y,d,selected)
    if p is None:return grid
    pred=x*p[0]+y*p[1]+p[2]
    inside=valid&(abs(pred-d)<.77)
    if inside.sum()<.54*len(d) or (side[:,inside].sum(1)>20).sum()<3:return grid
    yy,xx=np.ogrid[:grid.shape[0],:grid.shape[1]]
    far=(xx*3*p[0]+yy*3*p[1]+p[2])
    if np.min(far)<1. or np.ptp(far)>max(12.,peak*.65):return grid
    # Stronger disparity is nearer. Background regions are explanatory
    # evidence only. They never supply an extrapolated object point.
    return np.where((grid>(far+1.05)*64)&ok,grid,np.uint16(0))

def supporting_depth(h,pts,k,Q):
    """A second extent estimate uses rays through measured side inliers.
    A sparse or partly occluded extent is not sufficient to expand the box.
    """
    depth=h['depth']
    V,n=h['V'],h['n']
    O,e,m,w=frame(V,k,n)
    u=(Q-O)@e
    residual=(Q-O)@m
    t=(Q-O)@n
    sigma=max(.085,h["res"]*1.48)
    precision=abs(float(O@m))*Q[:,2]*sigma/F
    band=(np.abs(residual)<np.maximum(.05,2.55*precision))&(u>=0)&(u<w)&(t>.09*depth)&(t<1.22*depth)
    if band.sum()<55:return depth
    P=Q[band]
    denom=P@m
    if np.min(denom)<.01:return depth
    t1=((P*((O@m)/denom)[:,None])-O)@n
    a=np.quantile(t1,[.60,.85,.985])
    if a[0]>.8*depth or a[1]<.67*depth or abs(a[2]/depth-1)>.115:return depth
    last=a[2]/.985
    return float(.42*last+.58*depth)

def detect(g,left,right):
    g=remove_backdrop(g)
    return solve(core.analyze(g,left,right),g,left,right)

def solve(result,g,left,right):
    if result is None:return
    data,h,pts,segs=result
    data.update(side=None,visible=False,steps=False)
    if not data["clipped"] and data["edges"].count(2)>=2:
        Q=coords(pts)
        trial,hints=shifted(h,pts,segs)
        side,visible=core.side_check(trial,pts,segs)
        if not side and h['res']>.18:
            split=split_planes(pts,h,segs)
            if split is not None:
                alt=core.fitted(pts,g,split,segs)
                upd,bends=shifted(alt,pts,segs)
                edge,vis=core.side_check(upd,pts,segs)
                if edge and upd['conf'].count(2)>=2:
                    trial,hints,side,visible=upd,bends,edge,vis
        data["visible"]=visible
        k=side["k"] if side is not None else None
        if k is None and any(hints):
            k=max((i for i in range(4) if hints[i]),key=lambda i:hints[i]['support'])
        if k is not None:
            depth=side["distance"] if side else hints[k]['extent']
            refined=refine(trial,pts,[left,right],k,depth)
            if refined is not None:
                trial=dict(trial,**refined)
                support=np.min(refined['support'],axis=0)
                rim=support[4]>=10
                if not rim:
                    change=contrast(trial['V'],trial['n'],k,trial['depth'],[left,right])
                    rim=len(change)==2 and all(t[0]>=.75 and t[1]>=1.8 for t in change)
                extent=supporting_depth(trial,pts,k,Q)
                near=support[k]>=9 or (support[:4]>=10).sum()>=3
                if update_face(data,trial,pts,Q):
                    data["steps"]=True
                    h=trial
                    if not data["clipped"]:
                        data['side']=stereo_side(trial,Q,pts,k,rim,extent,hints[k] is not None,near)
            elif side and not any(hints):
                data['side']=dict(side,back=False)
    data.update(upright=int(abs(h["R"][1,1])>=abs(h["R"][1,0])),
              alignment=round(float(np.max(abs(h["R"][1,:]))),4),
              axis=h['n'].round(6).tolist(),lengths=h["dims"].round(5).tolist())
    return data

