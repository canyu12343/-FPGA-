"""Independent evidence for near-uniform objects. No new depth values.
Geometry is a hypothesis. Test the same measured roof against a flat print,
both in the original integer disparity samples and with paired image creases.
"""
import cv2
import numpy as np
from udp_contest_v9 import reliable
from rigid_kernels_v9 import project_jacobian
from silhouette_v71 import rot
from crease_support_v9 import check_seams
from contest_precision_v9 import FACTOR,budget


def oriented_roof(q6,conf,q,scene,noise):
    n,b,basis,cam=scene
    fx,fy,cx,cy,B,dcx=cam
    fb=fx*B
    top=project_jacobian(q,*scene,0)[0][1::2]
    lo=np.maximum(0,np.floor(top.min(0)).astype(int)-3)
    hi=np.minimum(q6.shape[::-1],np.ceil(top.max(0)).astype(int)+4)
    if min(hi-lo)<7:raise ValueError("small_roof")
    mask=np.zeros((hi[1]-lo[1],hi[0]-lo[0]),"u1")
    cv2.fillConvexPoly(mask,cv2.convexHull(np.rint((top-lo)*16).astype("i")),1,shift=4)
    dist=cv2.distanceTransform(mask,cv2.DIST_L2,5)
    interior=dist>max(2.,min(5.5,.4*dist.max()))
    sl=np.s_[lo[1]:hi[1],lo[0]:hi[0]]
    y,x=np.nonzero(reliable(q6[sl],conf[sl])&interior)
    if len(y)<40:raise ValueError("sparse_roof")
    x+=lo[0];y+=lo[1]
    ray=np.column_stack(((x-cx)/fx,(y-cy)/fy,np.ones(len(x))))
    floor=-(ray@n)*fb/b
    roof=floor*b/(b-q[5])
    if np.min(floor)<=0 or np.median(roof-floor)<6.*noise:raise ValueError("unseparated_roof")
    # Quadrants are in the box's own coordinates. A narrow rotated top can
    # cover only two screen quadrants despite having reliable points on all sides.
    world=(ray*(fb/roof)[:,None])@basis
    unit=((world-q[:2])@rot(q[2]))/q[3:5]
    good=np.max(abs(unit),axis=1)<.5
    d=q6[y,x].astype(float)/64.-dcx
    df=abs(d-floor)
    dt=abs(d-roof)
    true=good&(dt<3.*noise)&(df>3.*noise)
    false=good&(df<3.*noise)&(dt>3.*noise)
    votes=[]
    for i in range(4):
        inside=good&(unit[:,0]>=0 if i&1 else unit[:,0]<0)&(unit[:,1]>=0 if i&2 else unit[:,1]<0)
        a,k=int(true[inside].sum()),int(false[inside].sum())
        votes.append([a,k,int(inside.sum())])
    # A pixel far from both models is not a vote for either. An independent
    # optical test below is required before these counts can corroborate a fit.
    regions=sum(a>=3 and a>k and t>=6 for a,k,t in votes)
    if true.sum()<20 or regions<3 or true.sum()<=false.sum():raise ValueError("weak_roof_evidence")
    return dict(verified=int(true.sum()),flat=int(false.sum()),measured=int(good.sum()),sectors=regions,
                quadrants=votes,support_pct=float(100*true.sum()/max(1,interior.sum())),
                disparity_separation_px=float(np.median(roof-floor)),median_mm=float(fb/np.median(d[true])))


def line_pair(uv,edge):
    ends=uv[list(edge)]
    v=ends[1]-ends[0]
    normal=np.array([-v[1],v[0]])/np.linalg.norm(v)
    if normal@(uv[1::2].mean(axis=0)-ends[0])<0:normal=-normal
    return ends,normal


def parallax(q,scene,dy,pair):
    n,b,basis,cam=scene
    fx,fy,cx,cy,B,dcx=cam
    left,right=[project_jacobian(q,*scene,e)[0] for e in range(2)]
    right+=[0.,dy]
    shared=sorted(set(pair[0])&set(pair[1]))
    axes=set()
    evidence=[]
    for name in shared:
        e=tuple(map(int,name.split("-")))
        if len(e)!=2 or not set(e).issubset({1,3,5,7}) or e[0]^e[1] not in (2,4):raise ValueError("wrong_crease")
        axes.add(e[0]^e[1])
        l,ln=line_pair(left,e);r,rn=line_pair(right,e)
        votes=[]
        for j,t in enumerate((.25,.75)):
            a,bias=pair[0][name][j],pair[1][name][j]
            uv=(1.-t)*l[0]+t*l[1]+ln*a
            ray=np.r_[(uv-[cx,cy])/[fx,fy],1.]
            d=-fx*B*(ray@n)/b
            pred=d*b/(b-q[5])
            # Transfer the *observed* edge in the left image to the right. A
            # flat print should align under d, whereas a physical roof uses pred.
            def residual(d0):return float((uv+[-d0-dcx,dy]-r[0])@rn-bias)
            votes.append([residual(pred),residual(d)])
        evidence.append(dict(edge=name,error_px=votes))
    if axes!={2,4}:raise ValueError("one_crease_direction")
    def gap(v):return min(abs(flat)-abs(roof) for roof,flat in v["error_px"])
    margin=max(map(gap,evidence))
    if not np.isfinite(margin) or margin<=.5:raise ValueError("no_binocular_height")
    return dict(comparisons=evidence,minimum_gap_on_best_axis_px=margin)


def proof(images,q6,c,q,scene,desk,noise,fit):
    if not (0<noise and .46<fit["blur"]<1.6 and min(fit["gains"])>0 and abs(desk["shift_y_px"])<.5):
        raise ValueError("nonuniform_or_unstable")
    vertical=desk["shift_y_px"]
    pair=[check_seams(im,q,scene,e,fit["blur"],vertical) for e,im in enumerate(images)]
    h=parallax(q,scene,vertical,pair)
    r=oriented_roof(q6,c,q,scene,noise)
    sigma=np.asarray(fit["sigma_pct"],float)
    fx,_,_,_,B,_=scene[-1]
    z=r["median_mm"]
    L,W=sorted(q[3:5],reverse=True);H=q[5]
    depth=100.*desk["sigma_px"]*z/(fx*B)
    angle=100.*np.radians(desk["sigma_angle_deg"])
    tilt=angle*np.array([H/L,H/W,np.hypot(L,W)/H,np.hypot(L,W)/H])
    if sigma.shape!=(4,) or np.min(sigma)<=0 or min(depth,angle)<=0:raise ValueError("uncertain_pose")
    stress=FACTOR*np.sqrt(sigma**2+tilt**2+(depth*np.array([1.,1.,1.,3.]))**2)
    limit=budget(z)
    if not np.isfinite(stress).all() or max(stress)>=limit:raise ValueError("sensitive_to_tilt")
    return dict(photometric=h,measured=r,stress_pct=stress.tolist(),conditional=True,limit_pct=limit)

