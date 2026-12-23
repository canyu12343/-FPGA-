"""A binocular change on a measured support. Return one real FPGA point.

No dimensions, expected pose or model are read to pick this point. The
returned pixels mark a visible patch, never an inferred package centre.
All brightness comparisons are against reprojected empty ground. The
previous depth is excluded from the location computation.
"""
import cv2
import numpy as np
from udp_contest_v9 import reliable
from .. import field_corner, field_rim, measure
from ..panels import need
from . import metric_floor


def changes(blank):
    levels=[]
    for delta,sigma,valid in zip(blank.delta,blank.metrics["noise"],blank.valid,strict=True):
        need(delta.shape==valid.shape==(480,640) and np.isfinite(sigma) and sigma>0.,
             "invalid_illumination")
        levels.append(np.where(valid,abs(delta)/max(6.,3.2*sigma),0.).astype("f"))
    return levels


def eligible(blank,observed):
    """Compare both eyes on the current ray, including subpixel disparity."""
    chart=blank.floor.c
    q,supported=observed
    need(q.shape==supported.shape==(480,640) and q.dtype==np.uint16 and
         supported.dtype==np.bool_,"missing_current_depth")
    left,right=changes(blank)
    # Current Q6 is in left minus right pixel units. d_cx belongs in the
    # range equation only, never in the address of the matching right point.
    d=q.astype("f")/64.
    expected=blank.floor.pred
    foreground=(supported&(q>0)&(q<96*64)&(expected>4.)&(expected<94.)&
                (d-chart.cam["d_cx"]-expected>np.maximum(.50,.035*d)))
    y,x=np.nonzero(foreground&(left>1.))
    u=x-d[y,x]
    r=np.floor(u).astype(int)
    inside=(x>=4)&(x<636)&(r>=4)&(r<635)&(y>=4)&(y<476)
    r=r.clip(0,638)
    t=u-r
    # Both bracketing pixels must be inside the supported photometric
    # domain. Interpolate brightness, never the depth or confidence.
    valid=blank.valid[1][y,r]&blank.valid[1][y,r+1]
    confirmed=inside&valid&(((1.-t)*right[y,r]+t*right[y,r+1])>1.)
    seed=np.zeros_like(supported)
    seed[y[confirmed],x[confirmed]]=True
    return seed


def local_depth(q,mask):
    """Reject isolated or selectively changing pixels at a discontinuity."""
    d=np.where(mask,q,0).astype("f")/64.
    def total(a):
        return cv2.boxFilter(a.astype("f"),-1,(5,5),normalize=False,borderType=cv2.BORDER_CONSTANT)
    mass=total(mask)
    mean=total(d)/np.maximum(mass,1.)
    var=np.maximum(0.,total(d*d)/np.maximum(mass,1.)-mean*mean)
    gate=np.hypot(.20,.011*d)
    peak=mask&(mass>=9)&(var<gate*gate)&(abs(d-mean)<gate)
    return peak,mass


def cluster(q,mask):
    """Morphology links candidates. Only original, consistent rays may win."""
    peak,mass=local_depth(q,mask)
    need(peak.sum()>=64,"too_few_stable_rays")
    union=cv2.morphologyEx(peak.astype("u1"),cv2.MORPH_CLOSE,np.ones((9,9),"u1"))
    union=cv2.morphologyEx(union,cv2.MORPH_OPEN,np.ones((3,3),"u1"))
    count,labels,_,_=cv2.connectedComponentsWithStats(union,8)
    need(count>1,"no_spatial_group")
    support=np.bincount(labels[peak],minlength=count)
    support[0]=0
    idx=int(np.argmax(support))
    main=int(support[idx])
    need(main>=64,"too_few_joint_rays")
    support[idx]=0
    need(int(support.max())<.45*main,"competing_changes")
    y,x=np.nonzero(peak&(labels==idx))
    code=q[y,x]
    d=code/64.
    center=np.median(d)
    # An upright face can have a smooth disparity gradient across it.
    # A remote secondary layer cannot be filled into that surface.
    coherent=abs(d-center)<max(.60,.17*center)
    need(coherent.mean()>.73,"disjoint_surfaces")
    x,y=x[coherent],y[coherent]
    points=np.c_[x,y]
    lo,mid,hi=np.percentile(points,[4,50,96],axis=0)
    span=hi-lo
    need(min(span)>=10. and np.linalg.eigvalsh(np.cov(points.T))[0]>=7.,"unresolved_patch")
    # Choose a supported medoid. Its XYZ must be reversible to one original
    # pixel and code, even if the patch has a hole at the spatial median.
    cost=np.sum(((points-mid)/span)**2,axis=1)+.09*(1.-mass[y,x]/25.)
    cells=(x//4)+(y//4)*160
    order=np.argsort(cost,kind="stable")
    _,first=np.unique(cells[order],return_index=True)
    ids=order[np.sort(first)[:56]]
    return x[ids],y[ids],mass[y[ids],x[ids]],cost[ids],dict(rays=len(y),
            extent=[int(x.min()),int(y.min()),int(x.max()),int(y.max())])


def trace(frames,x,y,code):
    need(len(frames)==8,"eight_native_frames_required")
    q=np.array([f["disp_q"][y,x] for f in frames],dtype="u2")
    c=np.array([f["conf"][y,x] for f in frames],dtype="u1")
    ok=reliable(q,c)&((c&192)==192)
    agree=ok&(abs(q.astype("i")-code)<=24)
    same=np.flatnonzero(ok&(q==code))
    need(len(same)>0 and agree.sum()>=3 and agree[:4].any() and agree[4:].any(),
         "no_forward_and_backward_evidence")
    return int(same[-1]),[int(agree[:4].sum()),int(agree[4:].sum())]


def surrounding(q,mask,x,y):
    """Predict centre disparity from an annulus without its central 11x11."""
    # A smooth visible plane is affine in inverse depth. Adjacent windows
    # remain correlated; this is a consistency check, not an independent
    # depth observation or an uncertainty bound.
    window=16
    l,t=max(x-window,0),max(y-window,0)
    yy,xx=np.nonzero(mask[t:y+window+1,l:x+window+1])
    xx=xx+l-x
    yy=yy+t-y
    outside=np.maximum(abs(xx),abs(yy))>=6
    a,b=xx[outside],yy[outside]
    if len(a)<52:return
    design=np.c_[a,b,np.ones(len(a))]
    disp=q[b+y,a+x]/64.
    coeff=np.array([0.,0.,np.median(disp)])
    for k in (3.,1.5,1.,1.):
        norm=np.hypot(.095,.005*coeff[2])*k
        weight=1./(1.+((disp-design@coeff)/norm)**2)
        right=design.T*weight
        matrix=right@design
        if np.linalg.det(matrix)<1.:return
        coeff=np.linalg.solve(matrix,right@disp)
    d=coeff[2]
    bound=np.hypot(.12,.005*d)
    residual=abs(disp-design@coeff)
    agree=residual<1.7*bound
    if agree.sum()<45 or agree.mean()<.64:return
    # Verify lateral support in four opposing half-spaces. A single edge
    # cannot explain a centre by unchecked extrapolation.
    if min(np.sum(agree&(z>3)) for z in (a,-a,b,-b))<7:return
    if np.linalg.norm(coeff[:2])>.16:return
    return float(d),float(np.median(residual)),float(bound),int(agree.sum())


def representative(q,foreground,frames,at_end):
    x,y,mass,central,info=cluster(q,foreground)
    samples=np.array([f["disp_q"][y,x] for f in frames])
    c=np.array([f["conf"][y,x] for f in frames])
    ok=reliable(samples,c)&((c&192)==192)
    values=samples[-1]/64.
    agree=ok&(abs(samples/64.-values)<.25)
    chosen=[]
    for j,(u,v) in enumerate(zip(x,y,strict=True)):
        half=agree[:,j]
        if not half[-1] or not at_end[v,u]:continue
        if min(half[:4].sum(),half[4:].sum())<2 or half.sum()<6:continue
        cert=surrounding(q,foreground,int(u),int(v))
        if cert is None:continue
        target,mad,bound,proof=cert
        spread=float(np.ptp(np.percentile(samples[half,j]/64.,[20,80])))
        delta=abs(values[j]-target)
        if delta>bound or spread>1.6*bound:continue
        score=.33*central[j]+(delta+.55*spread+.25*mad)/bound
        chosen.append((score,j,dict(neighbours=int(mass[j]),profile_px=target,residual_px=float(delta),
                        surround=proof,burst_span_px=spread,surround_median_px=mad)))
    need(bool(chosen),"no_supported_ray")
    _,j,verified=min(chosen,key=lambda z:z[0])
    return int(x[j]),int(y[j]),dict(info,**verified)


def point(blank,observed,frames):
    c=blank.floor.c
    cam=c.cam
    q=observed[0]
    need(len(frames)==8,"eight_native_frames_required")
    # The only exposure sent with a report is the last one. Enforce the
    # foreground requirement again at the exact code visible to the user.
    last=frames[-1]["disp_q"]
    at_end=eligible(blank,(last,observed[1]))
    x,y,patch=representative(q,eligible(blank,observed),frames,at_end)
    code=int(last[y,x])
    i,counts=trace(frames,x,y,code)
    need(i==7,"not_terminal")
    disp=code/64.
    need(disp>cam["d_cx"] and c.F*c.B>0.,"singular_native_ray")
    z=c.F*c.B/(disp-cam["d_cx"])
    xyz=np.array([z*(x-cam["cx"])/c.F,z*(y-cam["cy"])/cam["fy"],z])
    h=float(c.h+xyz@c.n)
    need(np.isfinite(xyz).all() and h>0.,"not_above_floor")
    return dict(kind="observed_patch",uv=[x,y],right=[x-disp,y],q6=code,frame_index=i,
                half_counts=counts,xyz_mm=xyz.tolist(),above_floor_mm=h,patch=patch,
                measured_center=False,accuracy_verified=False)


def observe(raw,cam,refs,support):
    """Failure is local. Never suppress, adjust or invent a cuboid."""
    out=dict(accepted=False,point=None,registered=False)
    try:
        need(len(refs)>0,"missing_reference")
        observations=field_corner.observed(raw)
        now=metric_floor.Floor.build(support,cam,observations)
        empty,report=metric_floor.compare_all(now,field_rim.data8(raw)[:2],refs)
        need(empty is not None,report.get("reason","no_checked_plane"))
        proof=empty.metrics["eyes"]
        out.update(registered=True,holdout_px=[e["median_px"] for e in proof],
                   inliers=[e["verified"] for e in proof],depth_remapped=False)
        candidate=point(empty,observations,raw)
        out.update(accepted=True,point=candidate)
    except measure.NUMERIC as exc:
        out["reason"]=str(exc)[:80]
    return out
