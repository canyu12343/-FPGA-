"""An untrusted, single-frame search window from signed support votes.

Never use a tile centroid as a return value. All points are actually measured
codes in the input Q6 raster. A null hypothesis on the rectified images and
the surrounding table must be rejected before proposing any location.
"""
from .plane_commands import preflight,plane_q6,reliable,camera_ok,np
from surface_window_v9 import Patch,check_component,FAIL,supported,coherence,alternative
from surface_consensus_v9 import confirm
from surface_compete_v9 import select,valid_proof
from silhouette_seed_v10 import check_planes
from surface_ops_v9 import native
import cv2

def summed(a):
    h,w=a.shape
    return a.reshape(h//8,8,w//8,8).sum((1,3),dtype="i")

def light(luma,q,c,cfg):
    p=plane_q6(cfg,q.shape)
    ok=reliable(q,c)&(p>=cfg["floor"])&(abs(q-p)<=cfg["margin"])
    on=summed(ok)>=48
    if on.sum()*20<on.size:raise ValueError("no_appearance_reference")
    y=summed(luma)[on]/64.
    center=float(np.median(y))
    spread=float(np.median(abs(y-center)))
    return dict(cfg,middle=round(center),width=max(6,round(1.4826*spread)),
                minimum=round(cfg["fb"]/3600.+cfg["dc"]))

def configure(luma,q,c,cam):
    if q.shape!=luma.shape or luma.dtype!="u1" or any(k%8 for k in q.shape):raise ValueError("not_tile_aligned")
    return light(luma,q,c,preflight(q,c,cam))

def evidence(luma,q,c,cfg):
    p=plane_q6(cfg,q.shape)
    d=q.astype("i")-p
    use=reliable(q,c)&(p>=cfg["floor"])&(q>=cfg["minimum"])
    count=summed(use)
    total=summed(np.where(use,q,0))
    def role(k):return summed(use&(d>=k))-summed(use&(d<=-k))
    score=role((cfg["margin"]+1)//2)+role(cfg["margin"])
    delta=summed(luma)-64*cfg["middle"]
    def pool(a):return cv2.boxFilter(a.astype('f'),-1,(3,3),normalize=False,borderType=cv2.BORDER_CONSTANT).astype("i")
    vote=pool(score)
    shown=pool(delta)
    # A weak or zero signed response can never be promoted by brightness alone.
    mask=(count>=16)&(vote>=48)&(abs(shown)>=18*64*cfg["width"])&(abs(delta)>=64*cfg["width"])&(np.sign(shown)==np.sign(delta))
    mask[[0,-1]]=False
    mask[:,[0,-1]]=False
    return dict(count=count,total=total,score=score,delta=delta,mask=mask)

def proposals(ev):
    hit=ev["mask"]
    new=hit.copy()
    new[1:]&=~hit[:-1]
    new[:,1:]&=~hit[:,:-1]
    if int(new.sum())>255:raise ValueError("candidate_overflow")
    nc,labels,stats,_=cv2.connectedComponentsWithStats(hit.astype('u1'),connectivity=4)
    rows=[]
    for k in np.argsort(-stats[1:,4],kind="stable")[:4]+1:
        x,y,w,h,n=map(int,stats[k])
        if n<4:break
        rows.append(dict(box=[8*x,8*y,8*(x+w)-1,8*(y+h)-1],tiles=n))
    return rows

def centroid(q,c,cam,cfg,window):
    x,y,X,Y=window
    if not(0<=x<X<q.shape[1] and 0<=y<Y<q.shape[0] and min(X-x,Y-y)>=7):raise ValueError("invalid_window")
    fx,fy,cx,cy,B,dc=coeff=tuple(cam[k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    ax,bx,offset=[cfg[k]/2.**22 for k in ("a","b","c")]
    p=np.array((fx*ax,fy*bx,offset+ax*cx+bx*cy-dc))
    sig=cfg["sigma_px"]
    sl=np.s_[y:Y+1,x:X+1]
    ys,xs=np.ogrid[sl]
    d=q[sl]*(1./64.)-dc
    sep=d-(ax*xs+bx*ys+offset-dc)
    ok=reliable(q[sl],c[sl])&(d>=fx*B/3600.)
    # Estimate subsequent depth on the stable interior only, since the
    # grouping pixels at either boundary share a ZNCC mask with the desk.
    pad=min(5,(X-x)//5,(Y-y)//5)
    use=ok&(xs>=x+pad)&(xs<=X-pad)&(ys>=y+pad)&(ys<=Y-pad)
    if use.sum()<30:raise ValueError("no_interior")
    d0=np.median(d[use])
    sd=max(2*sig,float(np.median(abs(d[use]-d0)))*1.4826,.01*d0)
    use&=abs(d-d0)<=3*sd
    j,i=np.nonzero(use)
    if len(i)<30 or 6*len(i)<ok.size:raise ValueError("weak_interior")
    z=fx*B/d[use]
    weights=1./(1.+((d[use]-d0)/sd)**2)
    weights/=weights.sum()
    a=(i+x-cx)/fx*z
    b=(j+y-cy)/fy*z
    xyz=[float(np.sum(t*weights)) for t in (a,b,z)]
    obj=dict(found=True,kind="visible_surface",n=(-p/np.linalg.norm(p)).tolist(),plane_d=fx*B/np.linalg.norm(p),
             plane_disp=p.tolist(),sigma=sig,box=window,support=cfg["supporters"],points=len(i),
             xyz_mm=xyz,u=xyz[0]*fx/xyz[2]+cx,v=xyz[1]*fy/xyz[2]+cy,
             kernel="win64" if native() else "reference")
    return obj,coeff,p,dict(samples=len(i),sep=float(np.median(sep[use])),effective=float(1./(weights@weights)))

def verify(pair,q,c,cam,cfg,box):
    item,coeff,p,status=centroid(q,c,cam,cfg,box)
    raw=check_component(q,c,pair,cam,coeff,p,cfg["sigma_px"],item)
    if not raw:raise ValueError("no_independent_depth")
    gate=confirm(raw,q,c,cam,pair)
    gate=select(gate,q,c,cam,pair)
    if not gate["found"] or not valid_proof(gate):raise ValueError(gate.get("reason","no_proof"))
    if gate["box"]!=box:raise ValueError("replaced_window")
    return gate,status

def search(pair,q,c,cam,cfg,windows):
    failures=[]
    for row in windows[:4]:
        try:
            box=row["box"]
            gate,stats=verify(pair,q,c,cam,cfg,box)
            return dict(found=True,proof=gate,stats=stats,declined=failures,field_verified=False)
        except FAIL as exc:failures.append(str(exc) or type(exc).__name__)
    return dict(found=False,reason="no_confirmed_tile",declined=failures,field_verified=False)

def inspect(l,r,q,c,cam):
    camera_ok(cam)
    check_planes((l,r),q,c)
    try:
        cfg=configure(l,q,c,cam)
        ev=evidence(l,q,c,cfg)
        hints=proposals(ev)
        return search((l,r),q,c,cam,cfg,hints),hints
    except FAIL as exc:
        return dict(found=False,reason=str(exc) or type(exc).__name__,field_verified=False),[]
