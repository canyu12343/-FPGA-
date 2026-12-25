"""One measured plane and one depth label map per OSC9 frame."""
from surface_ops_v9 import np,cv2,rank
from contest_locator_v9 import geometry,mad,corroborate
from contest_thin_surface_v9 import STEP,PATCH,appearance,regions,elevate
from udp_contest_v9 import reliable
from functools import lru_cache


@lru_cache(maxsize=128)
def indices(n):
    return np.random.default_rng(741).integers(n,size=(144,3))


def table(q,c,coeff):
    fx,fy,cx,cy,B,dc=coeff
    fb=fx*B
    h,w=q.shape
    idx,rays,weight=geometry(h,w,fx,fy,cx,cy)
    codes=q[idx]
    d=codes.astype("d")/64.-dc
    used=reliable(codes,c[idx])&(d>fb/9000.)&(d<fb/135.)
    n=int(used.sum())
    if n<max(70,.07*len(rays)):raise ValueError("no_stereo_support")
    v,r,wt=d[used],rays[used],weight[used]
    # Cross product of two edges in (normalized x, normalized y, disparity).
    # A nonvertical plane z = px*x + py*y + p0 is sufficient.
    tri=indices(n)
    a=r[tri[:,0]]
    e=r[tri[:,1]]-a
    f=r[tri[:,2]]-a
    den=e[:,0]*f[:,1]-e[:,1]*f[:,0]
    good=abs(den)>.008
    if not good.any():raise ValueError("support_span")
    u=v[tri[:,0]]
    da=v[tri[:,1]]-u
    db=v[tri[:,2]]-u
    den=np.where(good,den,1.)
    sx=(da*f[:,1]-db*e[:,1])/den
    sy=(db*e[:,0]-da*f[:,0])/den
    P=np.column_stack((sx,sy,u-sx*a[:,0]-sy*a[:,1]))
    scale=np.linalg.norm(P,axis=1)
    P=P[good&(sy>.12*scale)&(P[:,2]>.04*scale)&(abs(sx)<.55*scale)]
    if not len(P):raise ValueError("no_visible_table")
    tol=np.clip(.008*v,.10,.36)
    sample=slice(None,None,max(1,n//750))
    p=P[rank(r[sample],v[sample],P,wt[sample],tol[sample])]
    for _ in range(4):
        err=r@p-v
        ok=abs(err)<tol
        if ok.sum()<max(50,.12*n):raise ValueError("too_little_table")
        spread=np.clip(2.6*mad(err[ok]),.035,.21)
        A=r.T*(wt*ok/(1.+(err/spread)**2))
        p=np.linalg.solve(A@r,A@v)
    err=v-r@p
    ok=abs(err)<tol
    y,x=[a[used][ok] for a in idx]
    if len(x)<50 or np.ptp(x)<.42*w or np.ptp(y)<.19*h or (y>.55*h).sum()<30:
        raise ValueError("no_lower_support")
    norm=np.linalg.norm(p)
    if p[1]<=.12*norm or p[2]<=.04*norm:raise ValueError("support_orientation")
    sigma=max(1/64.,mad(err[ok]))
    lo,hi=np.quantile(v[ok],[.01,.99])
    far=max(fb/9000.,lo-max(.16*(hi-lo),.08*lo))
    return p,float(sigma),float(far),int(len(x)),float(fb/norm)


@lru_cache(maxsize=8)
def coords(h,w,fx,fy,cx,cy,step,offset):
    return ((np.arange(0,w,step,dtype="f")+offset-cx)/fx,(np.arange(0,h,step,dtype="f")+offset-cy)/fy)


def uv0(q,c,coeff,p,sigma,far,pair):
    fx,fy,cx,cy,B,dc=coeff
    n=-p/np.linalg.norm(p)
    u,v=coords(*q.shape,fx,fy,cx,cy,2,0.)
    floor=np.float32(p[0])*u[None,:]+np.float32(p[1])*v[:,None]+np.float32(p[2])
    raw=q[::2,::2]
    disp=raw.astype("f")/64.-np.float32(dc)
    reliable_q=reliable(raw,c[::2,::2])&(disp>max(far,fx*B/4500))&(disp<fx*B/135)
    delta=disp-floor
    high=reliable_q&(floor>.25)&(delta>max(.048,3.*sigma))&(delta>.002*disp)
    # Compute the photo-consistency map only if a measured shift can affect the mask.
    if (high&(delta>1.)).any():high&=(delta<=1.)|corroborate(disp,floor,reliable_q,dc,pair)
    if high.sum()<15:return
    mass=cv2.boxFilter(high.astype("u1"),cv2.CV_16U,(3,3),normalize=False,borderType=cv2.BORDER_CONSTANT)
    active=cv2.morphologyEx((mass>=4).astype("u1"),cv2.MORPH_CLOSE,np.ones((3,3),"u1"))
    count,label,stats,_=cv2.connectedComponentsWithStats(active,8,cv2.CV_32S)
    if count<2:return
    x,y,w,h,num=stats[1:].T
    eligible=(w>=4)&(h>=4)&(num>=24)&(num<.48*active.size)&(num>=.16*w*h)
    eligible&=(x>=1)&(y>=1)&(x+w<active.shape[1]-1)&(y+h<active.shape[0]-1)
    if not eligible.any():return
    Y,X=np.nonzero(high&(mass>=5))
    j=label[Y,X]
    rel=delta[Y,X]/np.linalg.norm(p)
    z=1.-rel*n[2]
    px=(u[X]-rel*n[0])*fx/z+cx
    py=(v[Y]-rel*n[1])*fy/z+cy
    rect=stats[j,:4]*2
    pad=5.+np.minimum(13.,.1*np.maximum(rect[:,2],rect[:,3]))
    good=(px>=rect[:,0]-pad)&(py>=rect[:,1]-pad)&(px<=rect[:,0]+rect[:,2]+pad)&(py<=rect[:,1]+rect[:,3]+pad)
    hits=np.bincount(j[good],minlength=count)[1:]
    eligible&=hits>=np.maximum(12,.25*num)
    if not eligible.any():return
    k=int(np.argmax(hits*eligible))
    keep=j==k+1
    X,Y=X[keep],Y[keep]
    if len(X)<max(15,.22*num[k]):return
    d=disp[Y,X]
    mid=np.median(d)
    strong=abs(d-mid)<=max(5*mad(d),6*sigma,.012*mid)
    if strong.sum()<max(15,.6*len(d)):return
    X,Y,d=X[strong],Y[strong],d[strong]
    if len(X)*4<2*PATCH**2 or min(np.ptp(X)+1,np.ptp(Y)+1)*2<PATCH:return
    depth=fx*B/d
    a,b,Z=[float(np.mean(val,dtype="d")) for val in (u[X]*depth,v[Y]*depth,depth)]
    if fx*B/Z-(a*p[0]/Z+b*p[1]/Z+p[2])<6*sigma:return
    return dict(xyz_mm=[a,b,Z],u=cx+fx*a/Z,v=cy+fy*b/Z,points=len(X),
                box=[int(X.min()*2),int(Y.min()*2),int(X.max()*2+1),int(Y.max()*2+1)])


def weak(q,c,coeff,p,sigma,b,pair):
    if any(size%STEP for size in q.shape):return None,None
    fx,fy,cx,cy,B,dc=coeff
    u,v=coords(*q.shape,fx,fy,cx,cy,STEP,(STEP-1)*.5)
    desk=np.float32(p[0])*u[None,:]+np.float32(p[1])*v[:,None]+np.float32(p[2])
    sl=np.s_[STEP//2::STEP,STEP//2::STEP]
    d=q[sl].astype("f")/64.-np.float32(dc)
    known=reliable(q[sl],c[sl])&(abs(d-desk)<2.5*sigma)
    signal,spread=appearance(pair,desk,known,dc)
    hits=[]
    masks=[]
    for mask in regions(signal,spread):
        m=elevate(q,c,coeff,p,sigma,b,mask,pair)
        if m:hits.append(m)
        masks.append(mask)
    best=max(hits,key=lambda t:t["points"]) if hits else None
    return best,masks

