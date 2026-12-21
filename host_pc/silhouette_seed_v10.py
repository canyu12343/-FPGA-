"""Geometric proposals on two rectified grayscale images, for *offline* review.

The only depth source is measured Q6. A silhouette can explain a desk print
just as well as a box. A proposal by itself must never publish an object.
"""
from workstation_depth_v9 import cv2, np
from contest_locator_v9 import plane
from udp_contest_v9 import reliable
from tangent_cuboid_v9 import base, dimensions, candidates
from desk_registration_v9 import register, transport
from rigid_kernels_v9 import project_jacobian
from silhouette_v71 import rot

FAIL = (ValueError, FloatingPointError, np.linalg.LinAlgError, cv2.error)
def need(ok, message):
    if not ok:
        raise ValueError(message)


def check_planes(images, q, conf):
    need(q.ndim == 2 and len(images) == 2 and q.dtype == np.uint16 and
         all(a.shape == q.shape and a.dtype == np.uint8 for a in (*images,conf)),
         "bad_observation")
    need(min(q.shape)>=64 and max(q.shape)<=4096,"unsupported_image")


def support(q, conf, cal):
    p, sigma, _, count, height = plane(q, conf, cal)
    table,_ = base(q,conf,cal,(-p/np.linalg.norm(p),height,sigma))
    return table, float(sigma), count


def box_iou(a,b):
    a,b = np.asarray(a),np.asarray(b)
    area = lambda t: np.prod(np.maximum(0,t[2:]+1-t[:2]))
    common=area(np.r_[np.maximum(a[:2],b[:2]),np.minimum(a[2:],b[2:])])
    return float(common/max(1,area(a)+area(b)-common))


def bounds(path):
    return np.r_[np.floor(path.min(axis=0)),np.ceil(path.max(axis=0))].astype(int)


def sites(q, conf, table, sigma):
    n,b,_,(fx,fy,cx,cy,B,dc) = table
    h,w = q.shape
    p = -n*(fx*B/b)
    step = max(2, int(np.sqrt(q.size/16000)))
    y,x=np.ogrid[2:h:step,2:w:step]
    ref = p[2]+(x-cx)*(p[0]/fx)+(y-cy)*(p[1]/fy)
    codes = q[2::step,2::step]
    good = reliable(codes,conf[2::step,2::step])
    valid = good & (ref>fx*B/9000.) & (abs(codes/64.-dc-ref)<max(.12,4.*sigma))
    iy,ix=np.nonzero(valid)
    xr=np.rint(ix*step+2-codes[iy,ix]/64.).astype(int)
    keep=(xr>2)&(xr<w-2)
    need(keep.sum()>=160,"insufficient_support")
    iy,ix=iy[keep]*step+2,ix[keep]*step+2
    return (iy,ix),(iy,xr[keep])


def pair_seed(images,q,conf,table,sigma,loc=None):
    """Use the table only for proposal matching. No contour-based depth."""
    n,b,_,(fx,fy,cx,cy,B,dc)=table
    tick=sites(q,conf,table,sigma)
    blurred=[cv2.GaussianBlur(im.astype("f"),(0,0),1.25) for im in images]
    proposals=[]
    for sign in (1,-1):
        left,right=[list(candidates(im,s,sign)) for im,s in zip(blurred,tick)]
        for a in left:
            x,y,u,v=bounds(a["path"])
            if loc and loc["found"] and box_iou([x,y,u,v],loc["box"])<.25:
                continue
            s,t=u+1-x,v+1-y
            m=np.zeros((t,s),"u1")
            cv2.fillPoly(m,[(a["path"]-[x,y]).astype("i")],1)
            sub=np.s_[y:v+1,x:u+1]
            yy,xx=np.ogrid[y:v+1,x:u+1]
            ground=-fx*B/b*(n[2]+n[0]*(xx-cx)/fx+n[1]*(yy-cy)/fy)
            d=q[sub]/64.-dc
            ok=(m>0)&reliable(q[sub],conf[sub])&(d>fx*B/5500)&(d<fx*B/135)&(ground>fx*B/10000)
            if ok.sum()<24:continue
            delta=d[ok]-ground[ok]
            likely=delta>2.*sigma
            observed=np.median(d[ok][likely]) if likely.sum()>=.1*len(delta) else np.median(d[ok])
            for r in right:
                dx,dy=a["center"]-r["center"]
                gap=abs(dx-observed-dc)
                if (dx<=dc or gap>max(4.,.25*observed) or abs(dy)>max(3.,.10*t)
                        or not .58<a["area"]/r["area"]<1.72):continue
                score=(likely.sum()+.08*len(delta))*min(r["contrast"],a["contrast"])/(1.+.25*gap+.3*abs(dy))
                proposals.append((float(score),a,r))
    need(proposals,"no_paired_proposal")
    proposals.sort(key=lambda a:-a[0])
    return proposals[0][1:]


def scene_dict(table):
    n,b,_,cam=table
    return dict(n=n.tolist(),b=float(b),cam=list(cam))


def unpack(data):
    n=np.asarray(data["n"])
    a=np.cross(n,[1.,0.,0.])
    a/=np.linalg.norm(a)
    return n,float(data["b"]),np.column_stack((a,np.cross(n,a))),tuple(data["cam"])


def geometry(q,table):
    n,b,basis,_=table
    center=basis@q[:2]+n*(q[5]*.5-b)
    R=np.column_stack((basis@rot(q[2]),n))
    return center,R


def seed(images,q,conf,cal,loc=None):
    check_planes(images,q,conf)
    tab,sigma,samples=support(q,conf,cal)
    edges=pair_seed(images,q,conf,tab,sigma,loc)
    q0,diag=dimensions(edges,tab)
    need(diag["rms_px"]<3.,"weak_tangents")
    fresh,desk=register(images,q,conf,tab,q0,sigma)
    dy=desk["shift_y_px"]
    t,fit=dimensions(edges,fresh,dy)
    need(fit["rms_px"]<3.,"weak_aligned_tangents")
    return dict(table=scene_dict(fresh),initial_table=scene_dict(tab),raw=q0.tolist(),
                start=t.tolist(),sigma=sigma,desk=desk,samples=samples,fit=fit,
                polarity=int(edges[0]["polarity"]),boxes=[bounds(a["path"]).tolist() for a in edges])
