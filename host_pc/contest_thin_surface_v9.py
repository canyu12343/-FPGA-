"""Sparse stereo evidence for thin objects close to the support plane.

The dense matcher is unchanged. A weak object may not have enough individually
significant pixels to form a connected component. Propose boundaries in both eyes,
then compare actual Q6 observations on the object to a surrounding ring. Neither
a bright patch nor a disparity streak by itself gives a new 3D location.
"""
import time
from contest_locator_v9 import locate as depth_locator,plane,mad,np,cv2,reliable
from plane_alignment_v9 import _shift
STEP=4
PATCH=11


def appearance(pair,desk,observed,dcx):
    h,w=desk.shape
    small=[cv2.GaussianBlur(cv2.resize(im,(w,h),interpolation=cv2.INTER_AREA).astype("f"),(0,0),1.1)
           for im in pair]
    u,v=np.arange(w,dtype="f")[None,:]-(desk+np.float32(dcx))/STEP,np.arange(h,dtype="f")[:,None]
    right=cv2.remap(small[1],u,np.broadcast_to(v,u.shape),cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
    common=(u>=1)&(u<w-1)&(desk>.25)
    known=observed&common
    if known.sum()<200:raise ValueError("little_table_appearance")
    residual=[]
    for image in [small[0],right]:
        flat=image[known]
        level=np.float32(np.median(flat))
        noise=max(3.,mad(flat))
        # Local background follows a broad lighting gradient, not the parcel.
        table=(known&(abs(image-level)<2.5*noise)).astype("f")
        def smooth(a):return cv2.boxFilter(a,-1,(35,35),normalize=False,borderType=cv2.BORDER_CONSTANT)
        exposure=(smooth((image-level)*table)/(40.+smooth(table)))
        bias=image-level-exposure
        residual.append(bias)
    a,b=residual
    joint=np.where(np.minimum(a,b)>0,np.minimum(a,b),np.minimum(0,np.maximum(a,b)))
    signal=np.abs(joint)
    signal[~common]=0
    return signal,max(3.,mad(joint[known]))


def regions(signal,spread):
    """Connected, bounded islands supported in both rectified images."""
    h,w=signal.shape
    strong=signal>max(18.,4.*spread)
    if not np.any(strong):return
    core=(signal>max(9.,2.5*spread)).astype("u1")
    count,lab,stats,_=cv2.connectedComponentsWithStats(core,8,cv2.CV_32S)
    mass=np.bincount(lab[strong],minlength=count)
    for j in np.argsort(-mass)[:6]:
        if j==0 or mass[j]<6:continue
        x,y,ww,hh,n=map(int,stats[j])
        if (x<2 or y<2 or x+ww>w-2 or y+hh>h-2 or n<15 or min(ww,hh)<4 or
            n>.20*signal.size or n<.2*ww*hh):continue
        local=np.s_[y:y+hh,x:x+ww]
        area=lab[local]==j
        half=.5*np.percentile(signal[local][area],75)
        mask=area&(signal[local]>=half)
        if mask.sum()<12:continue
        support=np.zeros((h,w),"u1")
        support[local]=mask
        yield support


def _alignment(pair,mask,table,x0,y0,slope,dcx):
    """Test the optical null (both eyes see the same desk) at native pixel positions."""
    y,x=np.nonzero(mask)
    idx=np.linspace(0,len(x)-1,min(len(x),512),dtype=int)
    y,x=y[idx],x[idx]
    disp=table[y,x]+dcx
    integer=np.rint(disp).astype(int)
    left,right=pair
    x=x+x0
    y=y+y0
    xr=x-integer
    use=(x>=8)&(xr>=8)&(x<left.shape[1]-8)&(xr<left.shape[1]-8)
    if use.sum()<80:raise ValueError("small_overlap")
    x,y,xr=x[use],y[use],xr[use]
    s=(disp[use]-integer[use])/(2.-slope)
    L,gL=_shift(left,y,x,s)
    R,gR=_shift(right,y,xr,-s)
    gain=np.clip(np.std(L)/max(1.,np.std(R)),.7,1.4)
    e=L-R*gain
    e-=np.median(e)
    g=(gL+gain*gR)/(2.-slope)
    noise=max(.6,mad(e))
    w=1/(1+(e/(2.5*noise))**2)
    info=w*g*g
    total=np.sum(info)
    if total<len(x)*4:raise ValueError("flat_texture")
    corr=np.corrcoef(L,R)[0,1]
    if not np.isfinite(corr) or corr<.75:raise ValueError("view_mismatch")
    gain_vec=-w*g*e
    patches=[]
    for top in (False,True):
        for high in (False,True):
            idx=((x>np.median(x))==high)&((y>np.median(y))==top)
            if info[idx].sum()>.06*total:patches.append(gain_vec[idx].sum()/info[idx].sum())
    if len(patches)<3:raise ValueError("unbalanced_texture")
    return float(gain_vec.sum()/total),float(max(np.std(patches)/np.sqrt(len(patches)),noise/np.sqrt(total)))


def corroborated(pair,inner,outer,table,x0,y0,slope,dcx):
    hi,sdhi=_alignment(pair,inner,table,x0,y0,slope,dcx)
    lo,sdlo=_alignment(pair,outer,table,x0,y0,slope,dcx)
    return hi-lo,float(np.hypot(sdhi,sdlo))


def elevate(q,c,coeff,p,sigma,b,support,pair):
    """Compare non-filled disparity to trusted table samples in a guard ring."""
    fx,fy,cx,cy,B,dcx=coeff
    sy,sx=np.nonzero(support)
    x0,y0,x1,y1=int(sx.min()*STEP),int(sy.min()*STEP),int((sx.max()+1)*STEP),int((sy.max()+1)*STEP)
    aa,bb=max(0,x0-24),max(0,y0-24)
    uu,vv=min(q.shape[1],x1+24),min(q.shape[0],y1+24)
    ys,xs=np.s_[bb:vv,aa:uu]
    y,x=np.ogrid[ys,xs]
    m=cv2.resize(support[bb//STEP:vv//STEP,aa//STEP:uu//STEP],(uu-aa,vv-bb),interpolation=cv2.INTER_NEAREST)
    ring=(cv2.dilate(m,np.ones((41,41),"u1"))>0)&(cv2.dilate(m,np.ones((17,17),"u1"))==0)
    # A full ZNCC footprint must fit where possible. Preserve a half-radius
    # core in a narrow silhouette instead of expanding a sparse depth mask.
    dist=cv2.distanceTransform(m,cv2.DIST_L2,5)
    mask=dist>min(PATCH//2,.5*dist.max())
    d=q[ys,xs].astype("f")*(1/64.)-np.float32(dcx)
    table=(x-cx)*(p[0]/fx)+(y-cy)*(p[1]/fy)+p[2]
    resid=d-table
    ok=reliable(q[ys,xs],c[ys,xs])&(d>fx*B/4500)&(d<fx*B/135)&(table>.25)
    # Only intended for small separation. Exclude periodic disparity jumps.
    ok&=abs(resid)<max(.5,12*sigma)
    inner=mask&ok
    outer=ring&ok&(abs(resid)<=4*sigma)
    if (inner.sum()<max(80,.40*mask.sum()) or outer.sum()<max(120,.25*ring.sum())):return
    center=float(np.median(resid[inner]))
    reference=float(np.median(resid[outer]))
    if abs(reference)>2*sigma:return
    # Adjacent disparity estimates share an 11x11 support window.
    scale=max(sigma,mad(resid[outer]),mad(resid[inner]))
    cells=min(25.,1./(1./inner.sum()+1./outer.sum())/(PATCH*PATCH))
    snr=(center-reference)/scale
    if snr<.5 or snr*np.sqrt(cells)<1.:return
    # Two *necessary* checks. A brightness patch cannot replace absent Q6,
    # and a biased Q6 patch cannot turn a printed label into a raised surface.
    try:
        motion,error=corroborated(pair,inner,outer,table,aa,bb,p[0]/fx,dcx)
    except ValueError:
        return
    if motion<=3.5*max(error,.004) or abs(motion-center+reference)>2*scale:return
    depth=fx*B/d[inner]
    yy,xx=np.nonzero(inner)
    X=float(np.mean((xx+aa-cx)*depth)/fx)
    Y=float(np.mean((yy+bb-cy)*depth)/fy)
    Z=float(np.mean(depth,dtype="d"))
    # Subtract the measured local table offset for the rise test only.
    # X, Y and Z above use the trusted Q6 samples without any correction.
    h=b*(center-reference)/float(np.median(d[inner]))
    if h<2 or h>=.95*b:return
    return dict(u=cx+fx*X/Z,v=cy+fy*Y/Z,xyz_mm=[X,Y,Z],box=[x0,y0,x1-1,y1-1],
                points=int(inner.sum()),separation_sigma=float(snr),
                block_score=float(snr*np.sqrt(cells)),ring_points=int(outer.sum()),
                optical_check_px=motion,optical_spread_px=error)


def locate(q,conf,cam,pair=None):
    start=time.perf_counter()
    first=depth_locator(q,conf,cam,pair)
    if pair is None or any(d%STEP for d in q.shape):return first
    coeff=tuple(float(cam[k]) for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    fx,fy,cx,cy,B,dcx=coeff
    reason="weak_depth_without_two_eye_support"
    try:
        if first["found"]:
            p,sigma,b,support=np.array(first["plane_disp"]),first["sigma"],first["plane_d"],first["support"]
            x,y,z=first["xyz_mm"]
            signed=fx*B/z-(x*p[0]/z+y*p[1]/z+p[2])
            # Non-overlapping +/-3 sigma bands. Only weak or missing components
            # need the more expensive two-eye check.
            x0,y0,x1,y1=first["box"]
            # The fast component counts one sample per 2x2 cell. Fewer
            # than two patch areas can be a single correlated mismatch.
            if (signed>=6*sigma and first["points"]*4>=2*PATCH**2 and
                min(x1-x0+1,y1-y0+1)>=PATCH):return first
        else:
            if first["reason"] not in ("no_bounded_object","unsupported_footprint","weak_surface","empty_desk"):return first
            p,sigma,_,support,b=plane(q,conf,cam)
        # Pixel centres of the downsampled appearance grid.
        u=(np.arange(0,q.shape[1],STEP,dtype="f")+(STEP-1)*.5-cx)/fx
        v=(np.arange(0,q.shape[0],STEP,dtype="f")+(STEP-1)*.5-cy)/fy
        desk=np.float32(p[0])*u[None,:]+np.float32(p[1])*v[:,None]+np.float32(p[2])
        sample=np.s_[STEP//2::STEP,STEP//2::STEP]
        d=q[sample].astype("f")/64.-np.float32(dcx)
        known=reliable(q[sample],conf[sample])&(abs(d-desk)<2.5*sigma)
        signal,spread=appearance(pair,desk,known,dcx)
        hits=[h for mask in regions(signal,spread) if (h:=elevate(q,conf,coeff,p,sigma,b,mask,pair))]
        if hits:
            item=max(hits,key=lambda h:h["points"])
            return dict(found=True,kind="visible_surface",evidence="two_eyes_q6_ring",**item,
                        support=support,n=(-p/np.linalg.norm(p)).tolist(),plane_d=b,plane_disp=p.tolist(),
                        sigma=sigma,ms=(time.perf_counter()-start)*1000)
    except (ValueError,np.linalg.LinAlgError,cv2.error) as exc:
        reason=str(exc)
    return dict(found=False,kind="visible_surface",reason=reason,ms=(time.perf_counter()-start)*1000)
