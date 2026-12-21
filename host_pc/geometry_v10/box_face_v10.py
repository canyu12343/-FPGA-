"""Live nonmetric rectangular face extraction. Only confirmed FPGA depths.
Any projection in this module is in image / relative model space, never mm.
The nominal field of view sets an angular prior. No known object geometry.
"""
import cv2
import numpy as np
import math
from . import box_native_v10 as native

def angle_sweep(x,count):
    return np.asarray([[[math.cos(t),-math.sin(t)],[math.sin(t),math.cos(t)]]
                       for t in np.linspace(-x,x,count)],dtype=np.float64)
IMAGE_AXES=angle_sweep(.22,13)
MODEL_AXES=angle_sweep(.21,15)

def extent_axes(points,seed,turns,cut):
    rotations=seed@turns
    if native.LIB is not None:
        r=native.axes(points,rotations,cut/100.,(100.-cut)/100.)
        if r is not None:return r
    def loss(E):
        lo,hi=np.percentile(points@E,[cut,100.-cut],axis=0)
        return float(np.prod(hi-lo))
    return min(rotations,key=loss)


def plane_fit(uc,vc,dc,use):
    if np.count_nonzero(use)<32:return None
    x,y,d=uc[use],vc[use],dc[use]
    if native.LIB is not None:
        res=native.fit(x,y,d)
        if res is not None:return res
    A=np.stack((x,y,np.ones_like(x)),1)
    p=np.linalg.lstsq(A,d,rcond=None)[0]
    for _ in range(4):
        r=abs(A@p-d)
        w=1/np.maximum(1.,(r/.40)**2)
        p=np.linalg.lstsq(A*w[:,None],d*w,rcond=None)[0]
    return p

def orient(rect):
    v=cv2.boxPoints(rect).astype(float)
    a,b=np.roll(v,-1,axis=0)[0]-v[0],np.roll(v,-2,axis=0)[0]-v[1]
    if a@a<b@b:a=b
    a=a/max(.01,np.linalg.norm(a))
    if a[0]<0:a=-a
    return np.stack((a,[-a[1],a[0]]),1)

def trapezoid(xy,E):
    low=np.percentile(xy,.8,axis=0)-1.5
    high=np.percentile(xy,99.2,axis=0)+1.5
    return np.array([[low[0],low[1]],[high[0],low[1]],[high[0],high[1]],[low[0],high[1]]])@E.T

def model(seed,ex,ey,ed,shape,step):
    x,y,d=ex*step,ey*step,ed
    use=np.abs(d-seed)<max(1.,.035*seed)
    if np.count_nonzero(use)<55:return
    m=np.zeros(shape,'u1')
    m[ey[use],ex[use]]=1
    # Connectivity is spatial and depth limited. Morphology proposes support only.
    near=cv2.dilate(m,np.ones((6,6),'u1'))
    num,tags,stats,_=cv2.connectedComponentsWithStats(near)
    for k in np.argsort(-stats[1:,cv2.CC_STAT_AREA])[:3]+1:
        ids=(tags[ey,ex]==k)&use
        if np.count_nonzero(ids)<55:continue
        p=plane_fit(x,y,d,ids)
        if p is None:continue
        for _ in range(3):
            residual=np.abs(d-p[0]*x-p[1]*y-p[2])
            ok=residual<max(.74,.018*seed)
            n=np.zeros(shape,'u1')
            n[ey[ids],ex[ids]]=1
            ids=ok & (cv2.dilate(n,np.ones((13,13),'u1'))[ey,ex]>0)
            if ids.sum()<45:break
            p=plane_fit(x,y,d,ids)
        if ids.sum()<55:continue
        a=np.column_stack((x[ids],y[ids]))
        # Reject isolated spurious points before fitting the broad outline.
        n=np.zeros(shape,'u1')
        n[ey[ids],ex[ids]]=1
        n=cv2.boxFilter(n,-1,(5,5),normalize=False)
        ids &= n[ey,ex]>=3
        if ids.sum()<55:continue
        a=np.column_stack((x[ids],y[ids]))
        E=orient(cv2.minAreaRect(a.astype('f')))
        # Change angle only on measured support. A trimmed envelope prevents
        # a single errant pixel setting the extent of an entire face.
        ax=extent_axes(a,E,IMAGE_AXES,1.)
        poly=trapezoid(a@ax,ax)
        local=(a-poly[0])@ax
        span=(poly[2]-poly[0])@ax
        if min(span)<22 or span[0]/max(span[1],.01)>8:continue
        bins=np.floor(local/span*[8,5]).astype(int)
        hit=(bins[:,0]>=0)&(bins[:,0]<8)&(bins[:,1]>=0)&(bins[:,1]<5)
        occ=len(np.unique((bins[hit,0]+bins[hit,1]*8)))/40.
        density=len(a)*step**2/np.prod(span)
        center=poly.mean(axis=0)
        dist=np.linalg.norm((center-[320,240])/[320,240])
        border=bool((poly.min(0)<[9,8]).any() or (poly.max(0)>[631,472]).any())
        gain=float(np.median(abs(d[ids]-x[ids]*p[0]-y[ids]*p[1]-p[2])))
        s=float(len(a)*occ**1.4*min(1.,density/.22)/(1+dist**2*1.9)/(1+gain))
        if border:s*=.27
        yield dict(score=s,mask=ids,poly=poly,p=p,span=span,coverage=occ,ratio=density,
                   residual=gain,clipped=border,center=center,samples=len(a),median=float(np.median(d[ids])))

def samples(g,step=3):
    ey,ex=np.nonzero((g>64)&(g<6144))
    ed=g[ey,ex].astype(float)/64.
    v=ex*step>=ed
    ey,ex,ed=ey[v],ex[v],ed[v]
    return ex,ey,ed

def candidates(g,step=3,limit=6):
    ex,ey,ed=samples(g,step)
    pool=[]
    counts=np.bincount(np.rint(ed).astype(int),minlength=97)
    # Peak finding with adjacent-bin support, including a slanted plane
    # whose quantized centre lands on an integer boundary.
    hist=np.convolve(counts,[.4,1.,.4],"same")
    for i in range(limit):
        b=int(hist.argmax())
        if hist[b]<48:break
        hist[max(0,b-2):b+3]=0
        pool.extend(model(b,ex,ey,ed,g.shape,step))
    pool.sort(key=lambda r:-r["score"])
    return np.stack((ex*step,ey*step,ed),1),pool


# Nominal only. Shape coordinates are never cross-fed into measurement code.
F_NOMINAL=594.
def project(poly,p):
    d=poly@p[:2]+p[2]
    return np.stack([poly[:,0]-320,poly[:,1]-240,np.full(len(d),F_NOMINAL)],1)/d[:,None]


def grow(pts,g,h,step=3):
    # Grow a single connected plane in disparity, not a band around the seed.
    x,y,d=pts.T
    i=(x/step).astype(int);j=(y/step).astype(int)
    mask=h["mask"];p=h['p'].copy()
    start=int(mask.sum())
    for radius in (5,8,11,11,11):
        res=np.abs(d-(x*p[0]+y*p[1]+p[2]))
        within=res<np.maximum(.76,.021*d)
        im=np.zeros_like(g,"u1");im[j[mask],i[mask]]=1
        good=within&(cv2.dilate(im,np.ones((radius*2+1,)*2,'u1'))[j,i]>0)
        im[:]=0;im[j[good],i[good]]=1
        good &= cv2.boxFilter(im,-1,(5,5),normalize=False)[j,i]>=3
        if good.sum()<start*.6:break
        p1=plane_fit(x,y,d,good)
        if p1 is None:break
        p=p1
        delta=np.count_nonzero(good!=mask)
        mask=good
        if delta<4:break
    return mask,p

def normal(p):
    v=np.array([p[0]*F_NOMINAL,p[1]*F_NOMINAL,p[0]*320+p[1]*240+p[2]])
    return v/np.linalg.norm(v)
def image_uv(P,right=False):
    return (P[:,:2]-np.array([float(right),0]))*F_NOMINAL/P[:,2:]+[320.,240.]
def ortho(u):
    v=np.cross(np.array([0.,1.,0.]),u)
    if np.linalg.norm(v)<.01:v=np.cross(np.array([1.,0.,0.]),u)
    v/=np.linalg.norm(v)
    return np.stack((v,np.cross(u,v)),1)
def frame_estimate(pts,g,h):
    mask,p=grow(pts,g,h)
    T=pts[mask]
    proj=project(T[:,:2],p)
    n=normal(p)
    R=ortho(n)
    ctr=proj.mean(0)
    W=(proj-ctr)@R
    seed=orient(cv2.minAreaRect(W.astype('f')))
    E=extent_axes(W,seed,MODEL_AXES,.7)
    R=R@E
    return mask,p,T,ctr,n,R,(proj-ctr)@R

def lines_of(eye):
    seg=cv2.createLineSegmentDetector(cv2.LSD_REFINE_NONE).detect(eye)[0]
    if seg is None:return np.zeros((0,2,2))
    return seg.reshape(-1,2,2)*2.+.5

def local_lines(pair,p,C,R,min_px):
    out=[]
    for right,lines in enumerate(pair):
        length=np.linalg.norm(lines[:,1]-lines[:,0],axis=1)
        a=lines[length>=min_px].copy().astype(float)
        if not len(a):continue
        if right:a[:,:,0]=(a[:,:,0]+p[1]*a[:,:,1]+p[2])/(1.-p[0])
        X=project(a.reshape(-1,2),p).reshape(-1,2,3)
        W=(X-C)@R
        de=W[:,1]-W[:,0]
        le=np.linalg.norm(de,axis=1)
        keep=(le>1.e-4)&np.isfinite(le)
        if not np.any(keep):continue
        out.append(np.column_stack((W[keep].mean(1),de[keep],le[keep],np.full(keep.sum(),right))))
    return np.vstack(out) if out else np.empty((0,6))
def edge_list(X,lo,hi,r):
    choices=[]
    for j,(ax,side) in enumerate(((1,-1),(0,1),(1,1),(0,-1))):
        a=lo[ax] if side==-1 else hi[ax]
        # compare in-plane line and length, clipped to the opposing sides
        b=1-ax
        u0,u1=lo[b],hi[b]
        step=hi[ax]-lo[ax]
        span=u1-u0
        if min(span,step)<=.1:
            choices.append(np.empty((0,6)));continue
        mid=X[:,ax];along=X[:,b]
        d=X[:,ax+2];s=X[:,b+2]
        ratio=d/np.where(abs(s)>.0001,s,1.e-4)
        offset=side*(mid-a)
        cross=np.maximum(0,np.minimum(along+abs(s)/2,u1)-np.maximum(along-abs(s)/2,u0))
        ang=np.arctan(ratio)*(-1 if ax==0 else 1)
        keep=(abs(ang)<.175)&(abs(offset)<min(.148*step,.17*span,23*r))&(cross>max(min(.128*span,32*r),12*r))
        choices.append(np.column_stack([mid,along,cross,ang,X[:,5],offset])[keep])
    return choices

def bound_strips(A):
    # Compare the ends of independent strips. Suppress a thin strip of desk
    # or a chance coplanar surface beyond the actual supporting rectangle.
    bounds=np.percentile(A,[.55,99.45],axis=0)
    if len(A)<250:return bounds
    for j in (0,1):
        a=A[:,j];b=A[:,1-j]
        lower,upper=np.percentile(b,[2,98])
        bins=np.clip(((b-lower)*10/(upper-lower+1e-6)).astype(int),0,9)
        low=[];high=[]
        for k in range(10):
            q=a[bins==k]
            if len(q)>=15:
                q.sort()
                low.append(q[int(len(q)*.011)])
                high.append(q[-1-int(len(q)*.011)])
        if len(low)>=6:
            lo,hi=np.percentile(low,17),np.percentile(high,83)
            tol=.027*(hi-lo)
            bounds[0,j]=max(bounds[0,j],lo-tol)
            bounds[1,j]=min(bounds[1,j],hi+tol)
    return bounds

def medw(v,w):
    a=np.argsort(v)
    return v[a[np.searchsorted(np.cumsum(w[a]),.5*w.sum())]]
def outer_edges(X,axis,num,bounds,scale):
    other=1-axis
    lo,hi=bounds
    span=hi[other]-lo[other]
    thick=hi[axis]-lo[axis]
    cen=(lo[other]+hi[other])*.5
    direction=2*num-1
    s=X[:,other+2]
    slope=X[:,axis+2]/np.where(abs(s)>.001,s,1e-3)
    mid=X[:,axis]+slope*(cen-X[:,other])
    u=X[:,other]
    err=direction*(mid-bounds[num,axis])
    overlap=np.maximum(0,np.minimum(hi[other],u+abs(s)/2)-np.maximum(lo[other],u-abs(s)/2))
    good=(abs(slope)<.105)&(overlap>.245*span)&(err>-min(.22*thick,.25*span))&(err<min(.39*span,.95*thick,68*scale))
    a=np.flatnonzero(good&(X[:,5]==0))
    b=np.flatnonzero(good&(X[:,5]==1))
    if not len(a) or not len(b):return
    i=a[:,None];j=b[None,:]
    tol=max(4*scale,.028*span)
    valid=(abs(mid[i]-mid[j])<tol)&(abs(slope[i]-slope[j])<.06)
    quality=np.sqrt(overlap[i]*overlap[j])/span
    delta=.5*(err[i]+err[j])
    rating=quality/((1+(np.abs(slope[i])+np.abs(slope[j]))**2/.13**2)*(1+(delta/np.maximum(.25*thick,25*scale))**2)**.31)
    rating[~valid]=0
    k,l=np.unravel_index(np.argmax(rating),rating.shape)
    if rating[k,l]<.28:return
    return float((mid[a[k]]+mid[b[l]])/2),float(rating[k,l])

def fitted(pts,g,h,pair):
    mask,p,T,C,n,R,A=frame_estimate(pts,g,h)
    scale=1/np.median(T[:,2])
    X=local_lines(pair,p,C,R,15)
    bounds=bound_strips(A)
    edges=edge_list(X,*bounds,scale)
    good=np.vstack(edges)
    if len(good)>0:
        weights=good[:,2]**1.35/(1+(good[:,5]/(scale*11))**2)
        theta=medw(good[:,3],weights)
        if np.sum(good[:,2])<.3*np.sum(np.ptp(A,axis=0)):theta=0.
        co,si=np.cos(theta),np.sin(theta)
        E=np.array([[co,-si],[si,co]])
        R=R@E;A=A@E
        X[:,:2]=X[:,:2]@E;X[:,2:4]=X[:,2:4]@E
        bounds=bound_strips(A)
        edges=edge_list(X,*bounds,scale)
    conf=[]
    for j,(axis,num) in enumerate(((1,0),(0,1),(1,1),(0,0))):
        row=edges[j]
        tang=1-axis
        total=bounds[1,tang]-bounds[0,tang]
        default=bounds[num,axis]+(2*num-1)*scale*1.5
        if len(row)>0:
            pos,u,le,ang,eye,off=row.T
            w=le/(1+(ang/.040)**2)/(1+(off/(scale*16))**2)
            spread=abs(pos[:,None]-pos[None,:])/scale
            intensity=(1/(1+(spread/4)**2))@w
            best=int(np.argmax(intensity))
            consensus=spread[best]<4.5
            length=np.sum(le[consensus])
            both=len(set(eye[consensus]))==2
            reliable=(intensity[best]>total*(.21 if both else .36)) and length>=.38*total
            if reliable:
                default=np.average(pos[consensus],weights=w[consensus])
                conf.append(2 if both else 1)
            else:conf.append(0)
        else:conf.append(0)
        extended=outer_edges(X,axis,num,bounds,scale)
        if extended is not None and (conf[-1]<2 or extended[1]>.50):
            default=extended[0]
            conf[-1]=2
        bounds[num,axis]=default
    lo,hi=bounds
    V=np.array([lo,[hi[0],lo[1]],hi,[lo[0],hi[1]]])@R.T+C
    delta=T[:,2]-T[:,:2]@p[:2]-p[2]
    inside=((A>=lo-1.5*scale)&(A<=hi+1.5*scale)).all(1)
    return dict(V=V,n=n,mask=mask,p=p,T=T[inside],R=R,conf=conf,
                dims=hi-lo,res=float(np.median(abs(delta[inside]))),U=A[inside]-lo)

def analyze(g,left,right,preselected=None,edges=None):
    pts,hits=candidates(g,limit=4) if preselected is None else preselected
    if not hits:return None
    h=hits[0]
    if h['coverage']<.55 or h['ratio']<.075 or h['samples']<110 or h["score"]<46:return None
    pair=[lines_of(left),lines_of(right)] if edges is None else [x.result() for x in edges]
    fit=fitted(pts,g,h,pair)
    V,n,p,T,L,U=map(fit.get,('V','n','p','T','dims','U'))
    if len(T)<100 or np.min(V[:,2])<F_NOMINAL/96 or np.max(V[:,2])>F_NOMINAL:return None
    poly=image_uv(V);rp=image_uv(V,True)
    if np.min(L)<=0 or np.max(L)/np.min(L)>9:return None
    span=0.5*(np.linalg.norm(poly[1]-poly[0])+np.linalg.norm(poly[2]-poly[3])),0.5*(np.linalg.norm(poly[2]-poly[1])+np.linalg.norm(poly[3]-poly[0]))
    if min(span)<18:return None
    occ=np.floor(U/L*[10,6]).astype(int)
    coverage=np.unique(np.clip(occ[:,0],0,9)+10*np.clip(occ[:,1],0,5)).size/60
    if coverage<.52 or fit['res']>.75:return None
    border=bool((np.minimum(poly,rp).min(0)<[6,6]).any() or (poly.max(0)>[633,473]).any())
    stride=max(1,(len(T)+2080-1)//2080)
    sample=T[::stride]*[1,1,64]
    data=dict(poly=poly.round(2).tolist(),rpoly=rp.round(2).tolist(),
        corners=V.round(5).tolist(),span=np.round(span,1).tolist(),center=poly.mean(0).round(1).tolist(),
        n=len(T),points=sample.astype(int).tolist(),disp=round(float(np.median(T[:,2])),3),
        res=round(fit['res'],3),coverage=round(coverage,3),edges=fit["conf"],
        ratio=round(float(L[0]/L[1]),3),clipped=border,f=F_NOMINAL)
    return data,fit,pts,pair

def side_rim(V,n,k,bound,pair):
    """Independent silhouette test. The far contour must be reprojectable into
    BOTH eyes. The angle and true support of a line count, not its brightness."""
    ends=V[[k,(k+1)%4]]
    target=ends+n*bound
    ratings=[]
    for right,segs in enumerate(pair):
        uu,vv=image_uv(target,right)
        d=vv-uu
        length=np.linalg.norm(d)
        if length<10 or len(segs)==0:return 0.
        d/=length
        t=(segs-uu)@d
        a=(segs-uu)@np.array([-d[1],d[0]])
        error=np.max(abs(a),axis=1)
        frac=np.maximum(0,np.minimum(t.max(1),length)-np.maximum(t.min(1),0))/length
        tilt=np.abs(a[:,1]-a[:,0])/(1+np.abs(t[:,1]-t[:,0]))
        valid=(frac>.18)&(error<max(3.5,min(7.,length*.035)))&(tilt<.12)
        if not valid.any():return 0.
        ratings.append(float(np.sum(frac[valid]/(1+(error[valid]/5.)**2))))
    return min(ratings)

def side_check(fit,pts,pair):
    V,n=fit["V"],fit["n"]
    Q=np.column_stack((pts[:,0]-320,pts[:,1]-240,np.full(len(pts),F_NOMINAL)))/pts[:,2:]
    choices=[]
    vis=False
    for k in range(4):
        O=V[k]
        delta=V[(k+1)%4]-O
        width=np.linalg.norm(delta)
        a=delta/width
        inside=np.cross(n,a)
        # Two different optical centers. Triangulation requires binocular
        # visibility, not just the left-eye outline at grazing incidence.
        visibility=min(float(O@inside),float((O-[1.,0,0])@inside))
        if visibility<.02*O[2]:continue
        vis=True
        S=Q-O
        w,b,t=S@a,S@inside,S@n
        tol=np.clip(.039*width,3.2*O[2]/F_NOMINAL,10*O[2]/F_NOMINAL)
        gap=max(.07*min(fit["dims"]),5.*O[2]/F_NOMINAL)
        use=(w>0)&(w<width)&(t>gap)&(t<np.max(fit['dims'])*2.2)&(abs(b)<tol+.034*t)
        if use.sum()<32:continue
        ref=np.median(b[use]/t[use])
        near=use&(abs(b-ref*t)<tol)
        if near.sum()<32 or abs(ref)>.18:continue
        q=t[near]
        depth=float(np.percentile(q,97.5))
        if depth<gap*2:continue
        bins=np.floor(np.column_stack((w[near]/width,q/depth))*[6,5]).astype(int)
        occupied=np.unique(bins[(bins[:,1]<5)],axis=0)
        if (len(occupied)<12 or len(set(occupied[:,1]))<4 or len(set(occupied[:,0]))<5):continue
        far=(t>depth*.76)&near
        if far.sum()<6 or np.ptp(w[far])<.35*width:continue
        # Require a resolvable image width orthogonal to the common edge.
        ext=[]
        for right in (0,1):
            p0,p1,back=image_uv(np.array([O,O+delta,O+n*depth]),right)
            r=p1-p0
            ext.append(abs((back-p0)@np.array([r[1],-r[0]]))/max(1.,np.linalg.norm(r)))
        if min(ext)<6:continue
        rim,dist=max(((side_rim(V,n,k,t0,pair),t0) for t0 in depth*np.linspace(.95,1.2,9)),
                     key=lambda x:x[0]/(1+4*abs(x[1]/depth-1)))
        complete=bool(rim>=.29)
        if not complete:dist=depth
        use=near&(t<=dist+tol)
        chosen=pts[use]
        if len(chosen)<30:continue
        pts_q=(chosen[::max(1,(len(chosen)+850-1)//850)]*[1,1,64]).astype(int)
        choices.append(dict(k=k,coverage=round(len(occupied)/30.,3),distance=round(float(dist),5),
                            n=len(chosen),back=bool(complete),points=pts_q.tolist()))
    return max(choices,key=lambda v:(v['back'],v['coverage'],v['n'])) if choices else None,vis

def detect(g,left,right):
    res=analyze(g,left,right)
    if res is None:return None
    data,fit,pts,pair=res
    L=fit['dims']
    V=fit['V']
    # Axis index of the vertical projected edge for an upright two-pose scan.
    data['upright']=int(abs(fit["R"][1,1])>=abs(fit["R"][1,0]))
    data['alignment']=round(float(np.max(abs(fit["R"][1,:]))),4)
    data['axis']=fit['n'].round(6).tolist()
    data['lengths']=L.round(5).tolist()
    data['side'],data['visible']=side_check(fit,pts,pair) if not data['clipped'] and data['edges'].count(2)>=2 else (None,False)
    return data
