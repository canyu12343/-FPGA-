"""Two deliberate, near-frontal observations of adjacent faces on one base.

No image, fitted dimension, or reference object comes from the browser.
The operator supplies only the correspondence of the two adjacent faces.
Only scalar measurements and four 3-D points per view are kept between turns.
"""
import numpy as np
from . import measure as m, anchored, visible, stationary
from .panels import unit,need


def axes(plane):
    pts=np.array(plane["corners"],float)
    need(pts.shape==(4,3) and np.isfinite(pts).all(),"invalid_corners")
    u=pts[1]-pts[0]
    v=pts[3]-pts[0]
    if abs(unit(v)[1])<abs(unit(u)[1]):u,v=v,u
    U,V=unit(u),unit(v)
    V=V if V[1]>0 else -V
    U=U if U[0]>0 else -U
    N=unit(np.cross(U,V))
    need(V[1]>.80 and U[0]>.75 and N[2]>.72 and abs(U@V)<1.e-4 and
         np.max(abs(pts[1]+pts[3]-pts[0]-pts[2]))<.01,"not_upright")
    return pts.mean(0),U,V,N,np.linalg.norm(u),np.linalg.norm(v)


def stable(samples,frame,cam):
    need(len(samples)>=6,"insufficient_views")
    items=[axes(v) for v in samples]
    values=np.array([[*r[0],r[4],r[5]] for r in items])
    center=np.median(values,axis=0)
    mm=center[2]/cam["fx"]
    need(max(np.ptp(values[:,:3],axis=0))<4.*mm and
         max(np.ptp(values[:,3:],axis=0))<3.*mm,"moved_surface")
    xyz,u,v,n,w,h=items[-1]
    need(all(min(u@r[1],v@r[2],n@r[3])>np.cos(np.radians(3)) for r in items),"moved_surface")
    return dict(frame=frame,xyz=xyz.tolist(),u=u.tolist(),v=v.tolist(),n=n.tolist(),
                span=float(center[3]),rise=float(center[4]),samples=len(samples),
                spread_mm=np.ptp(values[:,3:],axis=0).tolist(),scale=float(mm))


def interval(rect,cam):
    # Coordinates relative to the face centre, in the camera of this view.
    # Require both eyes to lie inside the horizontal span. A second side
    # projecting past either vertical edge would make this width ambiguous.
    mid,u,v,n=(np.asarray(rect[k],float) for k in ("xyz","u","v","n"))
    half=rect["span"]*.5
    A=np.array([np.zeros(3),[cam["baseline_mm"],0.,0.]])-mid
    d=-A@n
    need(min(d)>0 and np.max(abs(A@u))<=half,"turn_to_front")
    return d,A@v


def vertical(rect,width,cam):
    # If the measured silhouette includes a visible lid/base, the extreme
    # edge lies behind the Q6 front. Intersect its ray with the translated
    # parallel plane. Do this per eye, without changing the measured depth.
    d,y=interval(rect,cam)
    h=rect["rise"]*.5
    upper=np.maximum(0.,-h-y)*width/d
    lower=np.maximum(0.,y-h)*width/d
    need(np.ptp(upper+lower)<1.5*rect["scale"],"eye_disagreement")
    first,last=float(upper.mean()),float(lower.mean())
    height=2.*h-first-last
    need(height>=12.*rect["scale"] and first+last<.20*height,"turn_to_front")
    return height,(first-last)*.5,first+last


def corners(record,width,height,shift):
    xyz,u,v,n=(np.asarray(record[k],float) for k in ("xyz","u","v","n"))
    base=xyz+shift*v-u*record["span"]*.5-v*height*.5
    return base+np.column_stack([(np.arange(8)&b)>0 for b in (1,2,4)])@np.stack((
        v*height,u*record["span"],n*width))


def pair(first,last,cam,*,same_upright_adjacent=False):
    need(same_upright_adjacent is True,"confirm_adjacent")
    a,b=first["frame"],last["frame"]
    need(all(a[k]==b[k] for k in ("epoch","cal")),"different_profile")
    need(a["tick"]!=b["tick"] and a["crc"]!=b["crc"] and a["id"]!=b["id"],"duplicate_view")
    # Distinct poses of a square footprint are not observable with this
    # protocol. Do not count exposing the same face twice as a new side.
    L,W=first["span"],last["span"]
    step=max(first["scale"],last["scale"])
    need(min(L,W)>12.*step and abs(L-W)>max(4.*step,.04*max(L,W)),"similar_views")
    need(np.dot(first["v"],last["v"])>np.cos(np.radians(5)),"different_base")
    h1,s1,adj1=vertical(first,W,cam)
    h2,s2,adj2=vertical(last,L,cam)
    need(abs(h1-h2)<max(2.*step,.025*min(h1,h2)),"height_conflict")
    # Also check the estimated bottom of each box lies on one stationary desk.
    def contact(r,h,s):
        return np.array(r["xyz"])+np.array(r["v"])*(s+h*.5)
    n=unit(np.array(first["v"])+np.array(last["v"]))
    delta=abs((contact(first,h1,s1)-contact(last,h2,s2))@n)
    need(delta<max(5.*step,.05*min(h1,h2)),"different_support")
    weights=np.square(1./np.array([first["scale"],last["scale"]]))
    h=float(np.average([h1,h2],weights=weights))
    model=m.geometry([L,W,h],corners(last,L,h,s2),cam)
    # Both complete re-projections must lie inside both fields of view.
    m.geometry([L,W,h],corners(first,W,h,s1),cam)
    return dict(method="two_confirmed_fronts",box=model,common_heights_mm=[h1,h2],
                corrections_mm=[adj1,adj2],base_difference_mm=float(delta),
                observations=[first,last],calibrated=True,accuracy_verified=False,
                assumption="adjacent_upright_silhouettes",single_frame=False)


def take(frames,geom):
    stationary.order(frames)
    cam=m.camera(geom)
    records=[]
    # An in-frame motion veto, independent of the selected edges. The image
    # comparison is for stationarity only, not a 3-D reconstruction.
    ref=np.stack([frames[0][k][::4,::4] for k in ("left","right")]).astype("i2")
    for f in frames:
        geom.identity(f)
        cur=np.stack([f[k][::4,::4] for k in ("left","right")])
        need((np.abs(cur-ref)>20).mean()<.05,"moved_surface")
        need(not m.describe(f)["dim"],"dim")
        data=m.planes(f)
        hw=geom.check(f)["proposal"]
        result=anchored.localize(data,cam,hw)
        if "plane" not in result:result=visible.estimate(data,cam,hw)
        if "plane" in result:records.append(result["plane"])
    need("plane" in result,"lost_last_face")
    v=stable(records,m.identity(frames[-1]),cam)
    interval(v,cam)
    return v
