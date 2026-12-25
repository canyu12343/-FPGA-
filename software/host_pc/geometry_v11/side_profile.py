"""Physical side visibility at a front corner of a rectangular package.

This is a 1-D fit on a pair of rectified brightness profiles. The plane,
pose, height and return depth must already be independently measured. This
model cannot create a disparity, supply a missing side, or choose an object.
"""
import cv2
import numpy as np
from scipy.special import ndtr
from .panels import need,unit,project


def pair(pts,images,cam,right,*,extended=False):
    j=2*int(right)
    a,b=pts[[j,j+1]]
    origin=np.array([[0.,0.,0.],[cam["baseline_mm"],0.,0.]])
    out=unit(pts[2]-pts[0])*(1. if right else -1.)
    inward=unit(pts[4]-pts[0])
    depth=np.linalg.norm(pts[4]-pts[0])
    front=(a-origin)@inward
    need(np.min(front)>0. and depth>0.,"grazing")
    # Ray through the rear corner, intersected with the measured front plane.
    # The side has zero support on one eye if the eye lies inside this edge.
    over=(origin-a)@out
    frac=depth/(front+depth)
    middle=.5*(a+b)
    scale=middle[2]/cam["fx"]
    gap=frac*np.maximum(0.,over)/scale
    angle=unit(b-a)
    need(abs(inward@out)<.001 and abs(inward@angle)<.001 and scale>0.,"nonorthogonal")
    # Avoid sampling beyond the unobstructed part of a short front face.
    limit=min(7.,.24*np.linalg.norm(pts[2]-pts[0])/scale)
    need(limit>=5. and np.linalg.norm(b-a)/scale>=16.,"short_edge")
    far=limit+min(max(gap),8.)
    near=limit
    bottom,top=.17,.83
    if extended and np.max(gap)>0.:
        # A detector may have selected the rear silhouette instead of the
        # front seam. Probe enough of the interior to compare both choices.
        extent=np.max(gap/(1.-frac))
        need(extent<min(.43*np.linalg.norm(pts[2]-pts[0])/scale,36.),"grazing_side")
        far=limit+max(gap)
        near=limit+extent
        vertical=np.linalg.norm(b-a)
        cut=(origin-a)@angle*frac/vertical
        bottom=max(.15,max(cut)+.07)
        top=min(.85,min(1.-frac+cut)-.07)
        need((top-bottom)*vertical>=8.*scale,"no_common_strip")
    x=np.arange(-near,far+.125,.25)
    samples=np.linspace(bottom,top,37)
    coords=(a+samples[:,None]*(b-a))[:,None,:]+x[None,:,None]*scale*out
    profiles=[]
    for e,eye in enumerate(images):
        uv=project(coords,cam,e)
        need(np.isfinite(uv).all() and np.min(uv)>1. and
             np.all(uv<np.array(eye.shape[::-1])-2.),"edge_clipped")
        z=cv2.remap(eye,uv.astype("f"),None,cv2.INTER_LINEAR).astype("f")
        inside=np.median(z[:,:7],1)
        outside=np.median(z[:,-7:],1)
        step=outside-inside
        contrast=float(np.median(step))
        ok=step*np.sign(contrast)>max(12.,.35*abs(contrast))
        need(abs(contrast)>16 and int(ok.sum())>=20,"weak_sides")
        y=(z[ok]-inside[ok,None])/step[ok,None]
        profiles.append(np.median(y,axis=0))
    return x,np.array(profiles),gap,scale,over/scale,frac


def fit(data,*,blur=None,fold=True,extended=False):
    x,profiles,gap,scale,over,frac=data
    if fold and not extended:need(max(gap)<=8.,"wide_return")
    # Each candidate is a displacement in physical front-plane coordinates.
    # Integrate front, side and exterior under the same local optical blur.
    extent=max(gap/(1.-frac)) if extended else 0.
    delta=np.arange(-3.5-.125*np.ceil(8.*extent),3.501,.125)
    sigmas=np.arange(.6,2.41,.15) if blur is None else np.asarray([blur])
    count=len(sigmas)
    shift=np.repeat(delta,count)
    sigma=np.tile(sigmas,len(delta))
    d=shift[:,None,None]
    front=ndtr((x[None,None,:]-d)/sigma[:,None,None])
    if fold and np.any(gap>0.):
        span=np.maximum(0.,over[None,:,None]-d)*frac[None,:,None]
        rear=ndtr((x[None,None,:]-d-span)/sigma[:,None,None])
        # Both cameras should see a similar contrast on the same narrow
        # vertical strip. Exposure gain and offset were removed per scan.
        effect=front-rear
        alpha=np.sum((profiles-rear)*effect,(1,2))/np.maximum(1.e-9,np.sum(effect**2,(1,2)))
        alpha=np.clip(alpha,-.25,1.25)
        y=rear+alpha[:,None,None]*effect
    else:
        y=front
        alpha=np.ones(len(shift))
    residual=y-profiles[None]
    cost=np.mean(np.hypot(.08,residual)-.08,(1,2))
    k=int(np.argmin(cost))
    need(min(delta)+.125<shift[k]<max(delta)-.125,"boundary_limit")
    level=float(np.sqrt(np.mean(residual[k]**2)))
    by_eye=np.sqrt(np.mean(residual[k]**2,axis=1))
    outside=cost[abs(shift-shift[k])>=1.]
    profile=cost.reshape(len(delta),count).min(1)
    i=k//count
    a,b,c=profile[i-1:i+2]
    refined=shift[k]+.0625*(a-c)/max(1.e-10,a+c-2*b)
    return dict(change=float(refined*scale),shift=float(refined),alpha=float(alpha[k]),
        blur=float(sigma[k]),gap=gap.tolist(),rmse=level,worst=float(max(by_eye)),
        margin=float(min(outside)-cost[k]),cost=float(cost[k]))


def evaluate(box,data,cam,mode="shared",*,solver=fit):
    need(mode in ("step","free","shared","wide"),"bad_mode")
    wide=mode=="wide"
    pts=np.asarray(box["corners"],float)
    need(pts.shape==(8,3) and np.all(np.isfinite(pts)) and np.min(pts[:,2])>0.,"invalid_cuboid")
    sides=[pair(pts,data[:2],cam,k,extended=wide) for k in [0,1]]
    first,other=sorted([0,1],key=lambda j:max(sides[j][2]))
    readings=[None,None]
    readings[first]=solver(sides[first],fold=mode!="step",extended=wide)
    sigma=readings[first]["blur"] if (mode=="shared" or wide) else None
    readings[other]=solver(sides[other],blur=sigma,fold=mode!="step",extended=wide)
    u=unit(pts[2]-pts[0])
    improved=pts.copy()
    for j,r in enumerate(readings):
        ids=(np.arange(8)&2)==2*j
        improved[ids]+=(2.*j-1.)*r["change"]*u
    dims=np.linalg.norm(improved[[2,4,1]]-improved[0],axis=1)
    return improved,dims,readings


def depth_side(pts,data,cam,side):
    """Large inward corrections require a measured receding wall, not just ink."""
    from udp_contest_v9 import reliable
    _,_,q,c=data
    i=2*int(side)
    face=pts[[i,i+1,i+5,i+4]]
    left=project(face,cam)
    right=project(face,cam,1)
    for uv in (left,right):
        edge=uv[1]-uv[0]
        across=uv[3]-uv[0]
        width=abs(across@unit(edge[::-1]*[-1,1]))
        need(width>=7 and np.all(uv>=2.) and np.all(uv<np.array(q.shape[::-1])-2.),
             "no_side_span")
    x,y,w,h=cv2.boundingRect(left.astype("f"))
    mask=np.zeros((h,w),np.uint8)
    cv2.fillConvexPoly(mask,np.rint(left-[x,y]).astype("i"),1)
    v,u=np.nonzero(cv2.erode(mask,np.ones((7,7),"u1"),borderValue=0))
    y,x=v+y,u+x
    measured=reliable(q[y,x],c[y,x])
    need(measured.sum()>=max(24,.25*len(y)),"no_side_samples")
    y,x=y[measured],x[measured]
    r=(np.column_stack((x,y))-[cam["cx"],cam["cy"]])/[cam["fx"],cam["fy"]]
    rays=np.column_stack((r,np.ones(len(r))))
    u,w=map(unit,pts[[2,4]]-pts[0])
    fb=cam["fx"]*cam["baseline_mm"]
    need(abs(face[0]@u)>1.e-5 and face[0]@w>1.e-5,"no_side_angle")
    wall=fb*(rays@u)/(face[0]@u)
    front=fb*(rays@w)/(face[0]@w)
    q6=q[y,x]/64.-cam["d_cx"]
    good=(front-wall>.25)&(wall>0.)
    wins=good&(abs(q6-wall)<1.)&(abs(q6-wall)<abs(q6-front))
    v=unit(pts[1]-pts[0])
    world=(fb/wall[wins])[:,None]*rays[wins]
    strip=np.clip(np.floor(4.*((world-face[0])@v)/np.linalg.norm(face[1]-face[0])),0,3).astype(int)
    bins=int((np.bincount(strip,minlength=4)>=3).sum())
    need(wins.sum()>=24 and wins.sum()>.5*good.sum() and bins>=3,"unproven_side")
    return dict(wins=int(wins.sum()),available=int(good.sum()),bands=bins)


def review(box,data,cam,*,solver=fit):
    pts,dims,readings=evaluate(box,data,cam,"wide",solver=solver)
    need(all(r["worst"]<.09 and r["margin"]>.003 for r in readings),"weak_profile")
    for i,r in enumerate(readings):
        if abs(r["shift"])<=2.75:continue
        need(r["shift"]<0. and .1<r["alpha"]<.9,"ambiguous_seam")
        r["support"]=depth_side(pts,data,cam,i)
    return pts,dims,readings
