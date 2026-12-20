"""Binocular location. Keep Q6-only point coordinates and independent flat-print tests."""
import cv2
import numpy as np
import time
from udp_contest_v9 import reliable
from contest_thin_surface_v9 import corroborated,locate as original
from contest_surface_v9 import measured_hull,base,plane,larger,null_ok,observe
from tangent_cuboid_v9 import candidates

METHOD="q6_binocular_v9.3"


def coherence(pair,q,c,cam,p,sigma,box):
    fx,fy,cx,cy,B,dc=(cam[k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    x0,y0,x1,y1=box
    a,b=max(0,x0-26),max(0,y0-26)
    sl=np.s_[b:y1+27,a:x1+27]
    raw=q[sl]
    h,w=raw.shape
    y,x=np.ogrid[b:b+h,a:a+w]
    tab=(x-cx)*p[0]/fx+(y-cy)*p[1]/fy+p[2]
    disp=raw/64.-dc
    diff=disp-tab
    ok=reliable(raw,c[sl])&(tab>fx*B/9000.)&(x>dc+disp+8)
    obj=(x>=x0)&(x<=x1)&(y>=y0)&(y<=y1)
    ring=ok&((x<x0-7)|(x>x1+7)|(y<y0-7)|(y>y1+7))&(abs(diff)<max(.12,4*sigma))
    high=ok&obj&(diff>=2.*sigma)
    sep=float(np.median(diff[high])) if high.any() else 0.
    strong=high&(diff<max(3.*sep,sep+5.*sigma))
    if ring.sum()<120 or strong.sum()<80:return None
    try:
        val,err=corroborated(pair,strong,ring,tab,a,b,p[0]/fx,dc)
    except ValueError:val,err=0.,0.
    # Joint brightness modelling, evaluate disjoint blocks under Q6 and table
    yy,xx=np.nonzero(strong)
    ia=np.linspace(0,len(yy)-1,min(len(yy),2400),dtype=int)
    yy=yy[ia];xx=xx[ia]
    pts=np.s_[yy,xx]
    L=pair[0][yy+b,xx+a].astype('f')
    def warp(d):
        u=(xx+a-d[pts]-dc).astype('f')
        v=(yy+b).astype('f')
        return cv2.remap(pair[1],u,v,cv2.INTER_LINEAR).ravel().astype('f')
    D=warp(disp);T=warp(tab)
    gain=np.clip(np.std(L)/max(1.,np.std(D)),.7,1.4)
    def res(r):
        e=L-gain*r
        return abs(e-np.median(e)).clip(0,40)
    rd=res(D);rt=res(T)
    delta=rt-rd
    idx=(yy//11)*(1+w//11)+xx//11
    dof=np.bincount(idx)
    blocks=np.bincount(idx,weights=delta)
    valid=dof>=6
    reduction=blocks[valid]/dof[valid]
    mean=float(np.mean(reduction)) if len(reduction) else 0.
    se=float(np.std(reduction)/np.sqrt(len(reduction))) if len(reduction) else 1.
    rho=float(np.corrcoef(L,D)[0,1]) if min(np.std(L),np.std(D))>1 else 0.
    return dict(val=val,err=err,sep=sep,scale=sigma,confidence=val/max(.004,err),avg=mean,unc=se,
                blocks=len(reduction),rho=rho,significance=mean/max(.1,se))


def alternative(d):
    if not d:return False
    # Test a coherent phase against the support. Large displacements need
    # a separate validation on the actually received FPGA correspondences.
    phase=(d["val"]>3.5*max(.004,d["err"]) and d["sep"]<1. and
           abs(d["val"]-d["sep"])<=max(3*d["scale"],.5*d["sep"]))
    direct=(d["avg"]>3. and d["avg"]>6.*max(.1,d["unc"]) and d["rho"]>.8 and d["blocks"]>=8)
    return bool(phase or direct)


def valid_proof(r):
    typ=r.get("evidence")
    if typ=="two_eyes_q6_ring":
        return (r["points"]>=80 and r["ring_points"]>=120 and r["separation_sigma"]>=.5 and r["block_score"]>=1.
                and r["optical_check_px"]>3.5*max(.004,r["optical_spread_px"]) and r["optical_spread_px"]>=0)
    if typ=="q6_aligned":return alternative(r.get("match"))
    if typ not in ("q6_component","binocular_hull") or "optical" not in r:return False
    if typ=="binocular_hull" and (r["occupied"]<8 or r["points"]<40 or r["elevated"]<12):return False
    return bool(null_ok(r["optical"]))


def islands(im,sites,step):
    h,w=im.shape
    view=cv2.resize(im,(w//step,h//step),interpolation=cv2.INTER_AREA).astype("f")
    blurred=cv2.GaussianBlur(view,(5,5),.72)
    iy,ix=sites
    for sign in [1,-1]:
        for item in candidates(blurred,(iy//step,ix//step),sign):
            item["path"]=np.rint(item["path"]*step+(step-1)*.5)
            item["center"]=item["center"]*step+(step-1)*.5
            yield item


def contours(pair,q,c,cam,p,sigma):
    """Coarse-to-fine contour proposals. Full resolution Q6 is still used for validation."""
    fx,fy,cx,cy,B,dc=(cam[k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    h,w=q.shape
    step=2 if min(h,w)>=400 and not (h%2 or w%2) else 1
    stride=6 if w<1000 else 9
    sl=np.s_[2::stride,2::stride]
    y,x=np.ogrid[2:h:stride,2:w:stride]
    d=q[sl].astype("f")/64.-dc
    table=(x.astype("f")-cx)*(p[0]/fx)+(y.astype("f")-cy)*(p[1]/fy)+np.float32(p[2])
    sites=reliable(q[sl],c[sl])&(abs(d-table)<max(.12,4*sigma))&(d>fx*B/9000)
    yy,xx=np.nonzero(sites)
    xr=np.rint(xx*stride+2-d[yy,xx]-dc).astype(int)
    ok=(xr>2)&(xr<w-2)
    yy,xx,xr=yy[ok]*stride+2,xx[ok]*stride+2,xr[ok]
    if len(xr)<100:raise ValueError("insufficient_local_desk")
    L=list(islands(pair[0],(yy,xx),step))
    if not L:raise ValueError("no_bounded_silhouette")
    R=list(islands(pair[1],(yy,xr),step))
    best=None
    for left in L:
        path=left["path"].astype("i")
        u,v,s,t=cv2.boundingRect(path)
        mask=np.zeros((t,s),"u1")
        cv2.fillPoly(mask,[path-[u,v]],1)
        sl=np.s_[v:v+t,u:u+s]
        d=q[sl].astype("f")/64.-dc
        y,x=np.ogrid[v:v+t,u:u+s]
        ref=(x.astype("f")-cx)*(p[0]/fx)+(y.astype("f")-cy)*(p[1]/fy)+np.float32(p[2])
        raised=(mask>0)&reliable(q[sl],c[sl])&(d>ref+2.5*sigma)&(ref>fx*B/10000)&(d>=fx*B/4500.)&(d<=fx*B/135.)
        if raised.sum()<16:continue
        apparent=float(np.median(d[raised])+dc)
        for right in R:
            if left["polarity"]!=right["polarity"]:continue
            dx,dy=left["center"]-right["center"]
            gap=abs(dx-apparent)
            if (dx<=dc or gap>max(4.,apparent*.25) or abs(dy)>max(3.,.10*t)
                    or not .6<left["area"]/right["area"]<1.67):continue
            score=raised.sum()*min(left["contrast"],right["contrast"])/(1.+.2*gap+.2*abs(dy))
            if not best or score>best[0]:best=(score,(left,right))
    if not best:raise ValueError("no_stereo_silhouette")
    return best[1]


def consider(q,c,cam,pair,first):
    if first.get("evidence")=="two_eyes_q6_ring" and valid_proof(first):return first
    confirmed=None
    if first["found"]:
        p=np.asarray(first["plane_disp"])
        sigma,b,support=first["sigma"],first["plane_d"],first["support"]
        try:
            stats=observe(pair,q,c,cam,p,sigma,first["box"])
            if null_ok(stats):confirmed=dict(first,optical=stats,evidence="q6_component")
            else:
                match=coherence(pair,q,c,cam,p,sigma,first["box"])
                if alternative(match):confirmed=dict(first,match=match,evidence="q6_aligned")
        except (ValueError,np.linalg.LinAlgError,cv2.error):pass
        x,y,X,Y=first["box"]
        # Dense, independently corroborated depth already covers most of this object.
        if confirmed and first["points"]*4>.60*(X-x+1)*(Y-y+1):return confirmed
    else:
        p,sigma,_,support,b=plane(q,c,cam)
    try:
        edges=contours(pair,q,c,cam,p,sigma)
        path=edges[0]["path"]
        box=np.r_[path.min(0),path.max(0)].astype(int)
        if not confirmed or larger(first,box):
            stats=observe(pair,q,c,cam,p,sigma,box,silhouette=path)
            if null_ok(stats):
                scene,_=base(q,c,cam,(-p/np.linalg.norm(p),b,sigma))
                return measured_hull(q,c,scene,edges,p,sigma,support,stats)
    except (ValueError,np.linalg.LinAlgError,cv2.error):pass
    if confirmed:return confirmed
    return dict(found=False,kind="visible_surface",reason="no_binocular_elevation" if first["found"] else first["reason"])


def locate(q,conf,cam,pair):
    start=time.perf_counter()
    try:
        if pair is None or len(pair)!=2 or any(im.shape!=q.shape or im.dtype!="u1" for im in pair):
            raise ValueError("need_rectified_pair")
        result=consider(q,conf,cam,pair,original(q,conf,cam,pair))
        if result["found"] and not valid_proof(result):raise ValueError("no_valid_surface")
    except (ValueError,np.linalg.LinAlgError,cv2.error,FloatingPointError) as e:
        result=dict(found=False,kind="visible_surface",reason=str(e) or type(e).__name__)
    return dict(result,ms=(time.perf_counter()-start)*1000.)

