"""Measure an empty reference's suitability from rectified floor rays.

This mode never registers a disparity map. The target's 3-D support is fit
independently in each burst, with the same camera throughout. Only a 2-D
rotation on that support and translation in its two coordinates are unknown.
The rotation and translation are shared by both optical centres.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from scipy.optimize import least_squares
from .. import field_corner as fc,panels,field_reference as fr,measure
from ..panels import need


@dataclass
class Floor:
    c:object
    planes:np.ndarray
    pred:np.ndarray
    keep:np.ndarray
    footprint:np.ndarray

    @classmethod
    def build(cls,description,cam,observed):
        need("normal" in description and "height_mm" in description and "sigma_px" in description,
             "unavailable_floor")
        c=fc.Chart((description["normal"],description["height_mm"]),cam)
        need(np.isfinite([*cam.values(),c.h,description["sigma_px"]]).all() and
             0.<=description["sigma_px"]<1.,"invalid_precision")
        matrices=[]
        for eye in (0,1):
            K=np.array([[cam["fx"],0.,cam["cx"]-eye*cam["d_cx"]],
                        [0.,cam["fy"],cam["cy"]],[0.,0.,1.]])
            origin=np.array([eye*c.B,0.,0.])
            # Homogeneous floor position (u,t,1) in a basis measured from
            # the vertical projection of the LEFT optical centre.
            matrices.append(K@np.stack([c.u,c.t,-c.n*c.h-origin],axis=1))
        raw,stable=observed
        need(raw.shape==stable.shape==(480,640) and stable.dtype==np.bool_ and
             raw.dtype==np.uint16,"wrong_frame")
        y,x=np.mgrid[:480,:640]
        pred=-c.F*c.B/c.h*(c.n[0]*(x-cam["cx"])/c.F+c.n[1]*(y-cam["cy"])/cam["fy"]+c.n[2])
        tol=np.maximum(.18,np.minimum(.60,np.hypot(.009*pred,3.*description["sigma_px"])))
        good=stable&(pred>4.)&(pred<94.)&(abs(raw/64.-cam["d_cx"]-pred)<=tol)
        sparse=cv2.boxFilter(good.astype("f"),-1,(7,7))>=.13
        # A textureless tile may be surrounded by verified floor. Interpolate
        # the domain of the *brightness comparison* only. The unit of this
        # boolean array is neither a pixel disparity nor a distance.
        yy,xx=np.nonzero(sparse)
        need(len(xx)>50,"no_support_polygon")
        area=np.zeros_like(stable,dtype="u1")
        hull=cv2.convexHull(np.c_[xx,yy].astype("i"))
        cv2.fillConvexPoly(area,hull,1)
        distance=cv2.distanceTransform((~sparse).astype("u1"),cv2.DIST_L2,5)
        above=stable&(abs(raw/64.-cam["d_cx"]-pred)>np.maximum(1.25,3.*tol))
        other=cv2.boxFilter(above.astype("f"),-1,(11,11))>.33
        footprint=(area>0)&(distance<=.17*c.F)&(pred>4.)&(pred<94.)&~other
        return cls(c,np.stack(matrices),pred,sparse,footprint)

    def chart(self,uv,eye):
        return apply(np.linalg.inv(self.planes[eye]),uv)

    def support(self,uv,eye):
        p=self.chart(uv,eye)
        if eye:uv=apply(self.planes[0],p)
        x,y=np.rint(uv).astype(int).T
        inside=(x>=4)&(x<636)&(y>=4)&(y<476)
        return inside&self.keep[y.clip(0,479),x.clip(0,639)]


def apply(h,points):
    a=points@h[:,:2].T+h[:,2]
    need((np.abs(a[:,2])>1.e-10).all(),"grazing_floor")
    return a[:,:2]/a[:,2,None]


def matrix(p):
    m=np.eye(3)
    m[:2,:2]=panels.rotate(p[0])
    m[:2,2]=p[1:3]
    return m


def transfers(ref,now,p):
    return now.planes@matrix(p)@np.linalg.inv(ref.planes)


def correspond(ref,now,source,current):
    matches=[]
    for eye,(a,b) in enumerate(zip(source,current,strict=True)):
        x,u,s=a
        y,v,t=b
        need(s==t and min(len(x),len(y))>10,"missing_floor_textures")
        bf=cv2.BFMatcher()
        def find(m,n):
            return {(p.queryIdx,p.trainIdx) for p,q in bf.knnMatch(m,n,k=2)
                    if p.distance<.82*q.distance}
        pairs=sorted(find(u,v)&{(j,i) for i,j in find(v,u)})
        if not pairs:continue
        i,j=np.array(pairs).T
        a,b=x[i],y[j]
        good=ref.support(a,eye)&now.support(b,eye)
        good&=(np.linalg.norm(a-b,axis=1)<190.)
        matches.append(np.c_[a[good],b[good],np.full(good.sum(),float(eye))])
    need(len(matches)==2,"no_binocular_agreement")
    return np.concatenate(matches)


def start(ref,now,points):
    """Select orthonormal rotation on the floor, unit scale in millimetres."""
    need(len(points)>=6,"too_few_matches")
    eyes=points[:,4].astype(int)
    a,b=np.empty((2,len(eyes),2))
    for k in (0,1):
        use=eyes==k
        a[use]=ref.chart(points[use,:2],k)
        b[use]=now.chart(points[use,2:4],k)
    h,ok=cv2.estimateAffinePartial2D(a,b,method=cv2.RANSAC,ransacReprojThreshold=13.)
    need(h is not None and ok.sum()>=4,"no_metric_seed")
    ang=np.arctan2(h[1,0],h[0,0])
    off=np.median((b-a@panels.rotate(ang).T)[ok.ravel()>0],axis=0)
    return np.r_[ang,off]


def residual(ref,now,points,p):
    h=transfers(ref,now,p)
    diff=np.empty((len(points),2))
    for k in (0,1):
        group=points[:,4]==k
        diff[group]=apply(h[k],points[group,:2])-points[group,2:4]
    return diff


def motion(ref,now,points):
    p=start(ref,now,points)
    for width in (2.,.5):
        result=least_squares(lambda z:residual(ref,now,points,z).ravel(),p,loss="cauchy",
                             f_scale=width,x_scale=[.01,5.,5.],max_nfev=32)
        p=result.x
    need(np.isfinite(p).all(),"singular_transform")
    return p


def rows(ref,now,pairs,p):
    errors=np.linalg.norm(residual(ref,now,pairs,p),axis=1)
    proof=[]
    for eye in (0,1):
        ids=pairs[:,4]==eye
        good=ids&(errors<1.)
        y=pairs[good,2:4]
        spans=np.ptp(y,axis=0) if len(y)>1 else np.zeros(2)
        proof.append(dict(count=int(ids.sum()),inliers=int(good.sum()),
             columns=float(spans[0]),rows=float(spans[1]),
             cells=len(np.unique(np.floor(y[:,0]/80)+8*np.floor(y[:,1]/80))),
             residual=np.percentile(errors[ids],[50,80]).tolist() if ids.sum() else None))
    return proof


def certify(ref,now,pairs):
    """Fit on three spatial folds and predict unseen pixels in both eyes."""
    need(ref.c.cam==now.c.cam and np.isfinite(pairs).all(),"different_camera")
    need(abs(ref.c.h/now.c.h-1.)<.085 and ref.c.n@now.c.n>np.cos(np.deg2rad(5.)),
         "unrelated_floor")
    need(len(pairs)>=32,"few_metric_matches")
    # A tile is assigned using the reference ray lifted into a *common*
    # metric plane. The eyes cannot independently rotate or change scale.
    xy=np.empty((len(pairs),2))
    for eye in (0,1):
        pick=pairs[:,4]==eye
        xy[pick]=ref.chart(pairs[pick,:2],eye)
    scaled=xy/(.33*ref.c.h)
    tiles=np.floor(scaled).astype(int)
    group=tiles[:,0]%2+2*(tiles[:,1]%2)
    deltas=np.empty((len(pairs),2))
    held=[]
    for i in range(4):
        test=group==i
        need(test.sum()>=3 and len(test)-test.sum()>=20,"unspread_floor")
        p=motion(ref,now,pairs[~test])
        deltas[test]=residual(ref,now,pairs[test],p)
        held.append(p)
    residuals=np.linalg.norm(deltas,axis=1)
    p=motion(ref,now,pairs)
    need(abs(p[0])<np.deg2rad(7.) and np.linalg.norm(p[1:])<.16*ref.c.h,"large_camera_change")
    fit=residual(ref,now,pairs,p)
    spread=np.max(np.stack([np.linalg.norm(residual(ref,now,pairs,h)-fit,axis=1)
                            for h in held]),axis=0)
    report=[]
    for eye in (0,1):
        idx=pairs[:,4]==eye
        need(idx.sum()>=14,"few_matches_in_eye")
        e=residuals[idx]
        ok=idx&(residuals<1.5)
        y=pairs[ok,2:4]
        cells=len(np.unique(np.floor(y[:,0]/80)+8*np.floor(y[:,1]/80)))
        dist=np.ptp(y,axis=0) if len(y)>1 else np.zeros(2)
        q=np.median(e)
        rate=float(ok.sum()/len(e))
        report.append(dict(count=len(e),verified=int(ok.sum()),fraction=rate,median_px=float(q),
            p90_px=float(np.percentile(e,90)),tiles=cells,span=dist.tolist(),
            repeat_p90_px=float(np.percentile(spread[idx],90))))
    return p,dict(eyes=report,angle=float(np.rad2deg(p[0])),shift_mm=p[1:].tolist())


def select(metrics):
    for eye in metrics["eyes"]:
        need(eye["verified"]>=12 and eye["tiles"]>=5 and
             eye["span"][0]>240. and eye["span"][1]>90.,"floor_lacks_spread")
        need(eye["fraction"]>=.65 and eye["median_px"]<.85,"floor_ray_mismatch")
        need(eye["repeat_p90_px"]<.85,"unstable_transfer")
    return float(max(o["median_px"]+o["repeat_p90_px"] for o in metrics["eyes"]))


def brightness(warp,seen,valid):
    """Independent gain, bias and robust scale on verified floor pixels."""
    y,x=np.nonzero(valid)
    need(len(x)>=1800 and np.ptp(x)>200. and np.ptp(y)>80.,"too_little_floor")
    step=max(1,len(x)//8000)
    x,y=x[::step],y[::step]
    air=warp[y,x].astype(float)
    target=seen[y,x].astype(float)
    need(np.std(air)>4. and np.std(target)>4.,"no_floor_contrast")
    design=np.c_[air,np.ones(len(air))]
    bias=np.array([1.,np.median(target-air)])
    for _ in range(8):
        err=target-design@bias
        sigma=max(1.5,1.4826*np.median(abs(err-np.median(err))))
        mass=1./(1.+(err/(sigma*2.))**2)
        a=design.T*mass
        delta=np.linalg.solve(a@design,a@err)
        bias+=delta
    gain,b=bias
    need(.5<gain<1.7 and abs(b)<60. and sigma<13.,"illumination_shift")
    good=abs(target-design@bias)<3.*sigma
    need(good.mean()>.70,"too_many_changes")
    return warp*gain+b,float(sigma)


@dataclass
class Blank:
    floor: Floor
    delta: tuple
    valid: tuple
    metrics: dict


def change(ref,now,old,images,p,metrics):
    """Transport expected floor brightness only through supported pixels."""
    motions=transfers(ref,now,p)
    recorded=[]
    valid=[]
    noise=[]
    for eye,(im,current,h) in enumerate(zip(old,images,motions,strict=True)):
        def move(gray):
            return cv2.warpPerspective(gray.astype("f"),h,(640,480),flags=cv2.INTER_LINEAR,
                                       borderMode=cv2.BORDER_CONSTANT)
        raw=move(im)
        inside=(move(np.ones(im.shape,"f"))>.99999)
        inside=cv2.erode(inside.astype("u1"),np.ones((7,7),"u1"),borderValue=0)>0
        # Both old and new left-eye depth masks are projected onto the
        # correct eye. Do not treat unobserved portions as changed floor.
        def mapped(obj,area=False):
            if area:m=obj.footprint.astype("u1")
            else:m=cv2.dilate(obj.keep.astype("u1"),np.ones((13,13),"u1"))
            y=obj.planes[eye]@np.linalg.inv(obj.planes[0])
            return cv2.warpPerspective(m,y,(640,480),flags=cv2.INTER_NEAREST)
        past=move(mapped(ref))>.999
        now_here=mapped(now)>0
        mask=inside&(move(mapped(ref,True))>.999)
        light,sd=brightness(raw,current,inside&past&now_here)
        recorded.append((current-light).astype("f"))
        valid.append(mask)
        noise.append(sd)
    return Blank(now,tuple(recorded),tuple(valid),dict(metrics,noise=noise,
            active=[int(x.sum()) for x in valid],depth_remapped=False))


def compare_all(now,images,bank):
    """Select the most stable empty floor once, before examining a parcel."""
    current=tuple(fr.features(x) for x in images)
    accepted=[]
    reports=[]
    for bg in bank:
        note={}
        reports.append(note)
        try:
            need(now.c.cam==bg.cam,"other_camera")
            need(abs(bg.old["height_mm"]/now.c.h-1.)<.085,"unrelated_floor")
            need(now.c.n@bg.old["normal"]>np.cos(np.deg2rad(5.)),"unrelated_floor")
            ref=Floor.build(bg.old,bg.cam,bg.depth)
            matches=correspond(ref,now,bg.features,current)
            p,proof=certify(ref,now,matches)
            note.update(proof)
            weight=select(proof)
            note.update(admitted=True)
            accepted.append((weight,ref,bg,p,proof))
        except measure.NUMERIC as exc:note.update(reason=str(exc)[:72])
    if not accepted:return None,dict(candidates=reports,reason="no_checked_plane")
    weight,ref,bg,p,proof=min(accepted,key=lambda x:x[0])
    try:
        blank=change(ref,now,bg.images,images,p,proof)
        return blank,dict(candidates=reports,accepted=blank.metrics)
    except measure.NUMERIC as exc:return None,dict(candidates=reports,reason=str(exc)[:72])
