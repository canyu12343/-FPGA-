"""Development diagnostic. Cannot publish or override a station rejection.

Verify a proposed cuboid using a separate sparse table fit, unfilled Q6 support
and polarity-consistent edges sampled from native pixels in both cameras.
No search over scene labels, user-entered dimensions, or reference masks.
"""
import numpy as np
import cv2
from scipy.special import ndtr
from scipy.optimize import least_squares
from contest_locator_v9 import locate
from udp_contest_v9 import reliable
from rigid_kernels_v9 import project_jacobian

NAMES=("fx","fy","cx","cy","baseline_mm","d_cx")


def eligible(m,shape):
    """Only two disagreement modes. Preserve every other original veto."""
    if not m.get("valid") or m.get("route")!="observed_strips" or min(shape)<480:return False
    f=m["fit"]
    if not (f["converged"] and f["paired"]>=3 and f["p80_px"]<.55 and f["support"]>.60 and
            f["condition"] is not None and f["condition"]<350):return False
    return bool((f["veto"]==["geometry"] and 0<f.get("silhouette_iou",1)<=.75 and not m["publishable"]) or
                (not f["veto"] and f["accepted"] and m["publishable"] and
                 abs(m["plane_n"][2])>=.72 and f["change_fraction"]>.015))


def disparity_support(q6,conf,cam,pair,m,uv):
    hit=locate(q6,conf,cam,pair)
    if not hit["found"]:raise ValueError("no_locator")
    x0,y0,x1,y1=hit["box"]
    h,w=q6.shape
    if np.any(uv<3) or np.any(uv>=[w-3,h-3]):raise ValueError("clipped")
    xa,ya=np.minimum([x0,y0],np.floor(uv.min(0)).astype(int))
    xb,yb=np.maximum([x1,y1],np.ceil(uv.max(0)).astype(int))
    ys,xs=np.s_[ya:yb+1,xa:xb+1]
    y,x=np.ogrid[ys,xs]
    fx,fy,cx,cy,B,dcx=(float(cam[k]) for k in NAMES)
    d=q6[ys,xs].astype(float)/64.-dcx
    valid=reliable(q6[ys,xs],conf[ys,xs])&(d>fx*B/12000)&(d<fx*B/120)
    inside=(x>=x0)&(x<=x1)&(y>=y0)&(y<=y1)
    p=np.asarray(hit["plane_disp"])
    n=np.asarray(m["plane_n"])
    a=-fx*B*n/m["plane_d"]
    pred=lambda r:(x-cx)*(r[0]/fx)+(y-cy)*(r[1]/fy)+r[2]
    noise=max(m["desk_noise_px"],hit["sigma"],1/(64*np.sqrt(12)))
    drift=float(np.max(abs(pred(p-a)))/noise)
    angle=float(np.degrees(np.arccos(np.clip(n@hit["n"],-1.,1.))))
    delta=d-pred(p)
    height=hit["plane_d"]*delta/np.maximum(d,.25)
    fg=valid&inside&(delta>3.5*noise)&(height>2)&(height<.95*hit["plane_d"])
    sil=np.zeros_like(d,"u1")
    poly=cv2.convexHull(np.rint((uv-[xa,ya])*16).astype("i"))
    cv2.fillConvexPoly(sil,poly,1,shift=4)
    mask=sil>0
    iou=float(np.sum(fg&mask)/max(1,np.sum(fg|mask)))
    # Native trusted top samples supply one *soft* measurement, not one
    # independent observation per pixel. Overlapping ZNCC windows are correlated.
    roof=np.zeros_like(sil)
    cv2.fillConvexPoly(roof,cv2.convexHull(np.rint((uv[1::2]-[xa,ya])*16).astype("i")),1,shift=4)
    edge=cv2.distanceTransform(roof,cv2.DIST_L2,5)
    top=valid&(edge>min(6.,edge.max()*.45))
    if top.sum()<20:raise ValueError("insufficient_raw_roof")
    mid=float(np.median(height[top]))
    sigma=max(float(1.4826*np.median(abs(height[top]-mid))),
              float(hit["plane_d"]*noise/np.median(d[top])))
    return dict(raw_iou=iou,plane_diff_deg=angle,desk_delta_sigma=drift,
                roof_mm=mid,roof_sigma_mm=sigma,roof_pixels=int(top.sum()),
                foreground_px=int(fg.sum()),projected_px=int(mask.sum()))


def step_center(t,r):
    """Fit a signed blurred step and a linear illumination ramp in native pixels."""
    if t.size<36:return None
    offsets=np.arange(-2.,2.001,.125)
    # Only valid sensor pixels. No interpolation across a contrast transition.
    a=ndtr((t[None,:]-offsets[:,None])/.80)
    a-=a.mean(axis=1,keepdims=True)
    y=r-r.mean()
    # Remove constant and linear components from BOTH target and template.
    # Fitting one constant to each side alone follows printed stripes.
    u=t-t.mean()
    length=np.linalg.norm(u)
    if length<1.e-6:return None
    u/=length
    a-=np.outer(a@u,u)
    y-=(y@u)*u
    dot=a@y
    scale=np.sum(a*a,axis=1)
    gain=dot*dot/np.maximum(scale,1e-10)
    j=int(np.argmax(gain))
    if j==0 or j==len(offsets)-1:return None
    contrast=dot[j]/max(scale[j],1e-10)
    rms=np.sqrt(max(1.,(y@y-gain[j])/(len(y)-3)))
    if abs(contrast)<max(6.,1.5*rms):return None
    curvature=2*gain[j]-gain[j-1]-gain[j+1]
    if curvature<=0:return None
    sub=.5*(gain[j+1]-gain[j-1])/curvature
    return float(offsets[j]+sub*.125),float(contrast)


def outline(im,uv):
    """Return real pixel strip observations keyed by physical edge endpoints."""
    h,w=im.shape
    hull=cv2.convexHull(uv.astype("f"),returnPoints=False).ravel()
    out={}
    for i,j in zip(hull,np.roll(hull,-1)):
        i,j=sorted((int(i),int(j)))
        v=uv[j]-uv[i]
        length=np.linalg.norm(v)
        if length<13:continue
        tangent=v/length
        normal=np.array([-tangent[1],tangent[0]])
        if (uv.mean(0)-uv[i])@normal<0:normal*=-1
        a,b=np.maximum(np.floor(np.minimum(uv[i],uv[j])-5).astype(int),0)
        u,w1=np.minimum(np.ceil(np.maximum(uv[i],uv[j])+6).astype(int),[w,h])
        y,x=np.ogrid[b:w1,a:u]
        dx=x-uv[i,0]
        dy=y-uv[i,1]
        s=dx*tangent[0]+dy*tangent[1]
        t=dx*normal[0]+dy*normal[1]
        pad=max(3.,min(8.,length*.12))
        mask=(s>=pad)&(s<length-pad)&(abs(t)<4.5)
        s,t=s[mask],t[mask]
        r=im[b:w1,a:u][mask].astype(float)
        segments=max(1,int((length-2*pad)//10))
        previous=-1.
        for k in range(segments):
            center=pad+(k+.5)*(length-2*pad)/segments
            idx=abs(s-center)<18
            m=step_center(t[idx],r[idx])
            if m is None:continue
            fraction=float(s[idx].mean()/length)
            if (fraction-previous)*length<1:continue
            previous=fraction
            out[i,j,k,segments]=fraction,normal,m[0],m[1]
    return out


def pair_edges(left,right):
    """Require matched segment polarity and location in both images."""
    pairs=[]
    for (i,j,k,count),rec in left.items():
        f,_,delta,sign=rec
        candidates=[(abs(f-v[0]),key,v) for key,v in right.items() if key[:2]==(i,j)]
        if not candidates:continue
        df,key,other=min(candidates)
        if df>.51/max(key[-1],count) or sign*other[3]<=0 or abs(delta-other[2])>.55:continue
        pairs.append((df,key,i,j,rec,other))
    # A right segment may not validate two left segments.
    used=set()
    for _,key,i,j,l,r in sorted(pairs,key=lambda p:p[0]):
        if key in used:continue
        used.add(key)
        yield i,j,l,r


def edge_solution(images,q,n,b,basis,cam,lock_height,roof):
    base=[project_jacobian(q,n,b,basis,cam,e)[0] for e in (0,1)]
    if any(np.any(u<3) or np.any(u>=[images[0].shape[1]-3,images[0].shape[0]-3]) for u in base):
        raise ValueError("clipped_eye")
    matches=list(pair_edges(*(outline(im,uv) for im,uv in zip(images,base))))
    unique=len({(i,j) for i,j,*_ in matches})
    if unique<3 or len(matches)<6:raise ValueError("insufficient_bilateral_edges")
    data=[]
    for e in (0,1):
        i,j=np.array([row[:2] for row in matches]).T
        frac,norm,offset,_=zip(*(row[e+2] for row in matches))
        data.append((i,j,np.asarray(frac),np.asarray(norm),np.asarray(offset)))
    stop=5 if lock_height else 6
    def evaluate(x,jac=False):
        test=np.r_[x,q[5]] if lock_height else x
        vals=[]
        for e,(i,j,f,normal,offset) in enumerate(data):
            uv,J=project_jacobian(test,n,b,basis,cam,e)
            if jac:
                a=(1-f[:,None,None])*J[i]+f[:,None,None]*J[j]
                vals.append(np.einsum("ij,ijk->ik",normal,a[:,:,:stop]))
            else:
                du=uv-base[e]
                a=(1-f[:,None])*du[i]+f[:,None]*du[j]
                vals.append((normal*a).sum(axis=1)-offset)
        if not lock_height:
            hh,ss=roof
            # One robust term with a scale of one independent strip.
            vals.append(np.array([[0.,0.,0.,0.,0.,.25/ss]]) if jac else np.array([.25*(x[5]-hh)/ss]))
        return np.concatenate(vals)
    origin=q[:stop]
    scale=np.r_[max(q[3:]),max(q[3:]),1.,q[3:]][:stop]
    sol=least_squares(evaluate,origin,jac=lambda x:evaluate(x,True),loss="soft_l1",f_scale=.25,
                      bounds=(origin-.15*scale,origin+.15*scale),x_scale=scale,max_nfev=20)
    cond=np.linalg.cond(sol.jac*scale)
    if not sol.success or sol.active_mask.any() or not np.isfinite(cond):raise ValueError("no_second_fit")
    delta=sol.x[3:]/q[3:stop]-1.
    both=abs(evaluate(origin))[:2*len(matches)].reshape(2,-1)
    return dict(paired_edges=unique,pairs=len(matches),condition=float(cond),lock_height=bool(lock_height),
                change_fraction=float(np.max(abs(delta))),volume_change=float(abs(np.prod(1.+delta)-1)),
                eye_p80_px=np.percentile(both,80,axis=1).tolist(),
                refit_p80_px=float(np.percentile(abs(sol.fun[:2*len(matches)]),80)))


def crosscheck(images,q6,conf,cam,m):
    """No new dimensions. A diagnostic agreement is never a release decision."""
    report=dict(eligible=False,confirmed=False)
    try:
        if (q6.ndim!=2 or q6.dtype!=np.uint16 or conf.dtype!=np.uint8 or q6.shape!=conf.shape or
            len(images)!=2 or any(im.shape!=q6.shape or im.dtype!=np.uint8 for im in images)):
            raise ValueError("invalid_frame")
        if not eligible(m,q6.shape):return dict(report,reason="original_veto")
        report["eligible"]=True
        coeff=tuple(float(cam[k]) for k in NAMES)
        n=np.asarray(m["plane_n"],float)
        b=float(m["plane_d"])
        q=np.r_[m["center_table_mm"],m["yaw_rad"],m["dims_xy_mm"],m["H_mm"]]
        if (q.shape!=(6,) or n.shape!=(3,) or not np.isfinite(np.r_[q,n,b,coeff]).all() or
            min(q[3:])<=3 or not (.999<np.linalg.norm(n)<1.001) or min(coeff[0],coeff[1],coeff[4])<=0 or
            abs(n[0])>=.99 or b<=q[5]):raise ValueError("invalid_geometry")
        ex=np.cross(n,[1.,0.,0.])
        ex/=np.linalg.norm(ex)
        basis=np.column_stack((ex,np.cross(n,ex)))
        uv=project_jacobian(q,n,b,basis,coeff,0)[0]
        report.update(disparity_support(q6,conf,cam,images,m,uv))
        lock=m["fit"]["alignment"].get("used",False)
        roof=report["roof_mm"],report["roof_sigma_mm"]
        report.update(edge_solution(images,q,n,b,basis,coeff,lock,roof))
        rules=[(report["desk_delta_sigma"]<3 and report["plane_diff_deg"]<1,"support_disagreement"),
               (report["raw_iou"]>.75,"depth_silhouette"),
               (abs(q[5]-roof[0])<=3*roof[1],"roof_disagreement"),
               (max(report["eye_p80_px"])<.55 and report["refit_p80_px"]<.55,"image_residual"),
               (report["condition"]<350,"ill_conditioned"),
               (max(report["change_fraction"],report["volume_change"])<=.015,"refit_disagreement")]
        reasons=[s for ok,s in rules if not ok]
        report.update(confirmed=not reasons,reason=",".join(reasons) if reasons else "bilateral_agreement")
        return report
    except (ValueError,KeyError,TypeError,np.linalg.LinAlgError,cv2.error) as exc:
        return dict(report,reason=str(exc))
