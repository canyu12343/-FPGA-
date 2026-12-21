"""Experimental operator-aligned fronts. Estimate only *one* face per acquisition.

An independently detected rectangle fixes the search region, never distance.
Scale and surface tilt come from trusted Q6. The two rectified images constrain
the borders together. No desk reference, manual corners or reference size.
"""
import numpy as np
import cv2
from udp_contest_v9 import reliable
from . import panels as p,measure as m,burst,turn
from .panels import need


def proposals(image):
    """Rectangular luminance components touching the central third of the image."""
    h,w=image.shape
    a=cv2.GaussianBlur(np.rint(image).astype("u1"),(5,5),1.)
    ot=cv2.threshold(a,0,255,cv2.THRESH_BINARY+cv2.THRESH_OTSU)[0]
    samples=a[h//3:2*h//3:3,w//3:2*w//3:3]
    levels=np.unique(np.r_[ot,np.percentile(samples,[10,50,90]),
                         np.percentile(a[::4,::4],[4,96,99.4])].astype(int))
    table=[]
    for level in levels:
        for mask in (a>level,a<=level):
            hulls,_=cv2.findContours(mask.astype("u1"),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
            for poly in hulls:
                x,y,b,c=cv2.boundingRect(poly)
                if min(b,c)<12 or not (x<2*w/3 and y<2*h/3 and x+b>w/3 and y+c>h/3):continue
                if x<5 or y<5 or x+b>=w-5 or y+c>=h-5:continue
                fill=cv2.contourArea(poly)/((b-1.)*(c-1.))
                if fill<.65:continue
                rect=cv2.minAreaRect(poly)
                v=cv2.boxPoints(rect).astype(float)
                t=v[np.argsort(v[:,1])]
                top=t[:2][np.argsort(t[:2,0])]
                bottom=t[2:][np.argsort(t[2:,0])[::-1]]
                corners=np.vstack((top,bottom))
                if min(np.linalg.norm(np.diff(corners,axis=0),axis=1))<10.:continue
                score=fill**2*np.sqrt(b*c)/(1+np.linalg.norm(corners.mean(0)-[w/2,h/2])/80.)
                table.append((score,corners))
    chosen=[]
    for _,v in sorted(table,key=lambda t:-t[0]):
        if all(np.max(abs(t-v))>max(4.,.08*np.ptp(v,axis=0).min()) for t in chosen):
            chosen.append(v)
            if len(chosen)>=5:break
    return chosen


def plane(uv,cam,q,c):
    """Fit disparity over normalized rays with a weak frontal-view regularizer.

    The center is fit separately from the tilt. The prior acts only on
    the two tilt coefficients. Independent information is bounded by the
    number of 11 x 11 support footprints, not the raw number of pixels.
    """
    mask=cv2.fillConvexPoly(np.zeros(q.shape,"u1"),np.rint(uv).astype("i"),1)
    width=min(np.linalg.norm(np.diff(uv,axis=0),axis=1))
    border=min(6,int(.18*width))
    inner=cv2.erode(mask,np.ones((2*border+1,2*border+1),"u1"))
    iy,ix=np.where((inner!=0)&reliable(q,c))
    need(len(ix)>=24 and len(ix)>.15*inner.sum(),"insufficient_front_q6")
    rays=p.rays(np.column_stack((ix,iy)),cam)
    at=p.rays(uv.mean(0,keepdims=True),cam)[0]
    A=rays.copy()
    A[:,:2]-=at[:2]
    z=q[iy,ix]/64.-cam["d_cx"]
    v=np.array([0.,0.,np.median(z)])
    need(v[2]>0,"nonpositive_q6")
    # Estimate both slopes in the image frame. Explicit operator assumption
    # is frontal (near zero yaw), with a less restrictive vertical pitch.
    for _ in range(6):
        err=z-A@v
        scale=max(.08,1.4826*np.median(abs(err)))
        w=np.square(1./(1.+np.square(err/(2.5*scale))))
        penalty=np.square(scale/(v[2]*np.array([.065,.20])))*min(121.,len(ix))
        v=np.linalg.solve((A.T*w)@A+np.diag(np.r_[penalty,0.]),(A.T*w)@z)
        need(v[2]>0 and np.isfinite(v).all(),"invalid_q6")
    valid=abs(z-A@v)<max(.45,3.*scale)
    need(scale<.48 and valid.sum()>=24 and valid.mean()>.65,"multiple_surfaces")
    # Require support in both axes in the current hardware observation.
    spread=np.ptp(np.column_stack((ix,iy))[valid],axis=0)
    need(min(spread/np.ptp(uv,axis=0))>.34,"localized_print")
    v[2]-=v[:2]@at[:2]
    n=p.unit(v)
    need(n[2]>.92 and abs(n[0])<.18,"turn_to_front")
    o=cam["fx"]*cam["baseline_mm"]/np.linalg.norm(v)
    return n,o,float(scale),int(valid.sum())


def lift(uv,cam,n,o):
    rays=p.rays(uv,cam)
    need(np.min(rays@n)>.5,"grazing")
    return rays*(o/(rays@n))[:,None]


def project(cam,n,o,basis,rect):
    a,b,c,d=rect
    pts=np.array([[a,c],[b,c],[b,d],[a,d]])@basis.T+o*n
    return pts,np.stack([p.project(pts,cam,k) for k in (0,1)])


def steps(image,uv):
    """Fit contrast transitions in independent integer-pixel scan lines."""
    # Vertical pair at x0,x1 then horizontal pair at y0,y1.
    a=uv[[0,1,0,3]]
    b=uv[[3,2,1,2]]
    span=b-a
    lengths=np.linalg.norm(span,axis=1)
    need(np.min(lengths)>9. and np.min(uv)>7. and np.max(uv-image.shape[::-1])<-8.,"clipped_stereo")
    count=np.minimum(72,np.maximum(6,(.80*lengths).astype(int)))
    side=np.repeat(np.arange(4),count)
    t=.10+.80*(np.arange(len(side))-np.repeat(count.cumsum()-count,count)+.5)/count[side]
    middle=a[side]+span[side]*t[:,None]
    k=(side>=2).astype(int)
    rows=np.arange(len(k))
    ip=np.rint(middle).astype("i")
    pos=(ip[rows,1-k]-a[side,1-k])/span[side,1-k]
    target=a[side,k]+span[side,k]*pos
    along=ip[:,None,:]+np.eye(2,dtype="i")[k,None,:]*np.arange(-6,7)[None,:,None]
    vals=image[along[:,:,1],along[:,:,0]].astype(float)
    coord=along[rows,:,k]-target[:,None]
    # Find the local signed peak. Parabolic interpolation of the discrete
    # gradient uses no cross-eye brightness or correspondence search.
    smooth=(vals[:,:-2]+2.*vals[:,1:-1]+vals[:,2:])*.25
    g=np.diff(smooth,axis=1)
    x=coord[:,1:-2]+.5
    peak=1+np.argmax((abs(g)/(1.+(x/3.)**2))[:,1:-1],axis=1)
    left,ctr,right=[g[rows,peak+j] for j in (-1,0,1)]
    slope=2.*ctr-left-right
    ok=(abs(ctr)>=4.)&(slope*np.sign(ctr)>.1)
    delta=.5*(right-left)/np.where(ok,slope,1.)
    err=x[rows,peak]+np.clip(delta,-.5,.5)
    return side,pos,err,np.minimum(abs(ctr)/14.,1.)*ok,np.sign(ctr)


def outline(seed,data,cam,n,o):
    xyz=lift(seed,cam,n,o)
    u=p.unit(xyz[1]-xyz[0])
    B=np.column_stack((u,p.unit(np.cross(n,u))))
    mean=xyz.mean(0)
    axis=(xyz-mean)@B
    half=np.ptp(axis,axis=0)*.5
    mid=mean@B
    v=np.array([-half[0],half[0],-half[1],half[1],0.])
    unit=mean[2]/cam["fx"]
    radius=max(half)
    def geometry(param):
        T=p.rotate(param[4]/radius)
        center=mid@T
        return project(cam,n,o,B@T,param[:4]+center[[0,0,1,1]])
    for j in range(5):
        pts,uv=geometry(v)
        eps=.002*unit
        jac=np.stack([(geometry(v+d)[1]-uv)/eps for d in np.eye(5)*eps],axis=-1)
        equations=[]
        borders=[]
        for eye,img in enumerate(data[:2]):
            side,pos,err,weight,sign=steps(img,uv[eye])
            a=np.array([0,1,0,3])[side]
            b=np.array([3,2,1,2])[side]
            k=(side>=2).astype(int)
            idx=np.arange(len(side))
            slope=uv[eye,b]-uv[eye,a]
            ratio=slope[idx,k]/slope[idx,1-k]
            M=(1.-pos[:,None,None])*jac[eye,a]+pos[:,None,None]*jac[eye,b]
            D=M[idx,k]-ratio[:,None]*M[idx,1-k]
            w=weight/(1.+(err/(2.5 if j==0 else 1.25))**2)
            equations.append((err,w,D))
            stats=[]
            for s in range(4):
                rows=side==s
                good=rows&(weight>.10)&(abs(err)<1.25)
                stats.append([good.sum()/rows.sum(),
                    np.median(err[good]) if good.any() else 10.,np.sum(sign[good])/max(1,good.sum())])
            borders.append(stats)
        e,w,M=[np.concatenate(a) for a in zip(*equations)]
        need((w>.2).sum()>=36,"weak_rims")
        delta=np.linalg.solve((M.T*w)@M+np.eye(5)*(.01/unit**2),(M.T*w)@e)
        v+=np.clip(delta,-3.*unit,3.*unit)
    edges=np.array(borders)
    need(min(edges[:,:,0].ravel())>.45 and abs(edges[:,:,1]).max()<.85 and
         min((edges[0,:,2]*edges[1,:,2]))>0.,"unsupported_edges")
    need(max(abs(delta))<.6*unit,"moving_contour")
    pts,uv=geometry(v)
    return pts,uv,float(edges[:,:,0].mean())


def verify(edges,cam,q,c,n,o):
    # Exterior veto for printing on a larger face. Require a real disparity
    # step on at least two borders. Holes alone cannot establish a border.
    a,b=edges,np.roll(edges,-1,axis=0)
    t=np.linspace(.15,.85,36)
    mid=a[:,None,:]+(b-a)[:,None,:]*t[None,:,None]
    normal=np.stack(((b-a)[:,1],-(b-a)[:,0]),axis=1)
    normal/=np.linalg.norm(normal,axis=1,keepdims=True)
    uv=mid[:,:,None,:]+normal[:,None,None,:]*np.array([7.,10.,13.])[None,None,:,None]
    i,j=np.moveaxis(np.rint(uv).astype(int),-1,0)
    need(min(i.min(),j.min())>=0 and i.max()<q.shape[1] and j.max()<q.shape[0],"clipped")
    r=p.rays(uv.reshape(-1,2),cam)
    d=(cam["fx"]*cam["baseline_mm"]*(r@n)/o+cam["d_cx"]).reshape(i.shape)
    trusted=reliable(q[j,i],c[j,i])
    step=d-q[j,i]/64.
    inside=trusted&(abs(step)<.50)
    need(inside.mean((1,2)).max()<.5,"same_plane_outside")
    farther=(trusted&(step>.70)).mean((1,2))
    need((farther>.12).sum()>=2,"unknown_exterior")
    return farther


def solve(data,cam):
    left,_,q,c=data
    causes=[]
    out=[]
    for seed in proposals(left):
        try:
            n,o,sigma,count=plane(seed,cam,q,c)
            pts,uv,score=outline(seed,data,cam,n,o)
            outside=verify(uv[0],cam,q,c,n,o)
            # One face. A competing foreground rectangle is ambiguous.
            if all(np.linalg.norm(pts.mean(0)-r["center"])>3.*pts[:,2].mean()/cam["fx"] for r in out):
                out.append(dict(corners=pts.tolist(),center=pts.mean(0),score=score,
                                noise=sigma,count=count,background=outside.tolist()))
        except m.NUMERIC as e:causes.append(str(e))
    need(len(out)>0,causes[0] if causes else "no_centered_rectangle")
    need(len(out)==1,"ambiguous_faces")
    return out[0]


def take(frames,geom):
    images,peak=burst.guard(frames,geom)
    cam=m.camera(geom)
    records=[]
    # Average luminance for subpixel edge search. Each Q6 plane is from a
    # different original FPGA exposure. Require the actual endpoint too.
    left,right=images.mean(0,dtype="f")
    for f in frames:
        geom.identity(f)
        need(not m.describe(f)["dim"],"dim")
        try:
            plane0=solve((left,right,f["disp_q"],f["conf"]),cam)
            records.append(plane0)
        except m.NUMERIC:
            if f is frames[-1]:raise
    view=turn.stable(records,m.identity(frames[-1]),cam)
    turn.interval(view,cam)
    view.update(score=plane0["score"],q6=plane0["count"],noise=plane0["noise"],local_peak=peak)
    return view
