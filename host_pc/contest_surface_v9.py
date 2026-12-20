"""Location with explicit binocular rejection of desk prints and Q6-only centroids.

A component or stereo silhouette proposes a location. Test its appearance against
the supporting plane before allowing an XYZ. The optional upright hull only
excludes inconsistent measurements. No disparity value is overwritten or filled.
"""
import time
import numpy as np
import cv2
from contest_locator_v9 import plane
from contest_thin_surface_v9 import locate as original
from surface_null_v9 import observe
from tangent_cuboid_v9 import base,contours,dimensions
from silhouette_v71 import rot
from udp_contest_v9 import reliable

METHOD="q6_binocular_v9.2"
MULT=3.5


def null_ok(observation):
    t=observation
    return (np.isfinite([t["effect_px"],t["se_px"],t["fraction"],t["body"]["blocks"]]).all()
            and t["effect_px"]>MULT*max(.005,t["se_px"]) and t["se_px"]>=0.
            and t["fraction"]>=.1 and t["body"]["blocks"]>=3 and t["elevated"]>=12)


def q6_support(y,x,d,scene,q,sigma):
    """Exclude measured depths inconsistent with the stereo hull's visible face."""
    n,b,basis,cam=scene
    fx,fy,cx,cy,B,dc=cam
    R=np.column_stack((basis@rot(q[2]),n))
    center=basis@q[:2]+(q[5]*.5-b)*n
    c=center@R
    rays=np.column_stack(((x-cx)/fx,(y-cy)/fy,np.ones(len(x))))
    slope=rays@R
    denom=np.where(abs(slope)>1.e-12,slope,1.e-12)
    a,t=(c-q[3:]*.5)/denom,(c+q[3:]*.5)/denom
    front=np.minimum(a,t).max(1)
    back=np.maximum(a,t).min(1)
    # Angular pixel uncertainty propagated through the local planar intersection.
    real=(front<=back)&(front>135)&(front<4500.)
    expected=fx*B/np.maximum(front,135.)
    keep=real&(abs(d-expected)<=np.maximum(4.*sigma,.02*expected))
    return keep


def measured_hull(q,c,scene,edges,p,sigma,support,null):
    (n,b,basis,coeff)=scene
    fx,fy,cx,cy,B,dc=coeff
    pts=edges[0]["path"].astype("i")
    x0,y0,w,h=cv2.boundingRect(pts)
    mask=np.zeros((h,w),"u1")
    cv2.fillPoly(mask,[pts-[x0,y0]],1)
    sl=np.s_[y0:y0+h,x0:x0+w]
    # Analyse only actually matched sites in the left-eye contour.
    y,x=np.nonzero(reliable(q[sl],c[sl])&(mask>0))
    x+=x0
    y+=y0
    if len(x)<50:raise ValueError("no_hull_samples")
    d=q[y,x]/64.-dc
    floor=(x-cx)/fx*p[0]+(y-cy)/fy*p[1]+p[2]
    gap=d-floor-null["offset"]
    valid=(d>=fx*B/4500.)&(d<=fx*B/135.)&(gap>=-3.*sigma)
    if np.sum(valid)<40:raise ValueError("no_hull_range")
    # The raw Q6 must support elevation independently of image contrast.
    high=valid&(gap>2.5*sigma)
    if high.sum()<max(16,.025*len(x)):raise ValueError("no_elevation")
    extent=edges[0]["center"][0]-edges[1]["center"][0]-dc
    if extent<=0:raise ValueError("invalid_extent_depth")
    pose=False
    try:
        seed,proof=dimensions(edges,scene)
        if proof["rms_px"]<=2.5:
            inliers=valid&q6_support(y,x,d,scene,seed,sigma)
            if inliers.sum()>=max(40,.10*len(x)):
                valid=inliers
                pose=True
    except (ValueError,np.linalg.LinAlgError):pass
    if not pose:
        radius=max(4*sigma,.6,extent*max(w/fx,h/fy))
        valid&=abs(d-extent)<radius
    if valid.sum()<max(40,.08*len(x)) or (valid&high).sum()<12:raise ValueError("weak_hull")
    x,y,d=x[valid],y[valid],d[valid]
    # Stratify over visible regions. Each contribution is an original Q6 ray.
    # Capping bin population prevents one textured corner from setting the XYZ.
    row=np.minimum(5,(y-y0)*6//h)
    col=np.minimum(5,(x-x0)*6//w)
    cell=row*6+col
    counts=np.bincount(cell,minlength=36)
    present=counts>=max(1,min(5,len(x)//120))
    if present.sum()<8 or min(np.ptp(row),np.ptp(col))<3:raise ValueError("partial_hull")
    cap=max(2.,.5*np.median(counts[present]))
    weight=np.minimum(1.,cap/counts[cell])
    depth=fx*B/d
    P=np.column_stack(((x-cx)/fx*depth,(y-cy)/fy*depth,depth))
    X,Y,Z=np.average(P,axis=0,weights=weight).tolist()
    return dict(found=True,kind="visible_surface",evidence="binocular_hull",xyz_mm=[X,Y,Z],
                u=cx+fx*X/Z,v=cy+fy*Y/Z,box=[x0,y0,x0+w-1,y0+h-1],points=int(len(x)),
                occupied=int(present.sum()),pose_filter=pose,elevated=int((high&valid).sum()),
                n=n.tolist(),plane_d=float(b),plane_disp=p.tolist(),support=int(support),sigma=float(sigma),
                optical=null)


def larger(first,box):
    """An alternative silhouette must contain the original response, not another object."""
    a,b,u,v=first["box"]
    x,y,X,Y=box
    area=(u-a+1)*(v-b+1)
    overlap=max(0,min(X,u)-max(x,a)+1)*max(0,min(Y,v)-max(y,b)+1)
    return (overlap>=.60*area and (X-x+1)*(Y-y+1)>=1.15*area)


def adjudicate(pair,q,c,cam,first):
    confirmed=False
    if first["found"]:
        p=np.array(first["plane_disp"])
        sigma,b,support=first["sigma"],first["plane_d"],first["support"]
        try:
            stats=observe(pair,q,c,cam,p,sigma,first["box"])
            confirmed=bool(null_ok(stats))
            if confirmed:
                first=dict(first,optical=stats)
                first.setdefault("evidence","q6_component")
        except (ValueError,np.linalg.LinAlgError,cv2.error):pass
    else:
        p,sigma,_,support,b=plane(q,c,cam)
    scene,_=base(q,c,cam,(-p/np.linalg.norm(p),b,sigma))
    try:
        edges=contours(pair,q,c,scene,sigma)
        path=edges[0]["path"]
        box=np.r_[path.min(0),path.max(0)].astype(int)
        if not confirmed or larger(first,box):
            stats=observe(pair,q,c,cam,p,sigma,box,silhouette=path)
            if null_ok(stats):
                return measured_hull(q,c,scene,edges,p,sigma,support,stats)
    except (ValueError,np.linalg.LinAlgError,cv2.error):pass
    if confirmed:return first
    return dict(found=False,kind="visible_surface",reason="no_binocular_elevation" if first["found"] else first["reason"])


def locate(q,conf,cam,pair):
    t=time.perf_counter()
    try:
        if pair is None or len(pair)!=2 or any(im.shape!=q.shape or im.dtype!="u1" for im in pair):
            raise ValueError("need_rectified_pair")
        result=adjudicate(pair,q,conf,cam,original(q,conf,cam,pair))
    except (ValueError,cv2.error,np.linalg.LinAlgError,FloatingPointError) as e:
        result=dict(found=False,kind="visible_surface",reason=str(e) or type(e).__name__)
    return dict(result,ms=(time.perf_counter()-t)*1000.)
