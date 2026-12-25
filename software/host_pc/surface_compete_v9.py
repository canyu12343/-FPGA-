"""Check a weak component against two untouched strips in the same rectified rows.

A perspective ramp close to the horizon can move both eye patches coherently
without belonging to the target. Only reopen an already challenged component if
its disparity rise is unresolved against the local scatter. A new silhouette
must pass the existing binocular, support-plane and measured-Q6 checks.
"""
import math,time
from surface_consensus_v9 import (locate as previous,confirm,valid_proof as prior_proof,
    challenged,np,FAIL)
from surface_sparse_v9 import base,hull,contours
from udp_contest_v9 import reliable
METHOD="q6_compete_v9.8"
RADIUS=6


def applies(a):
    return a.get("found") and a.get("evidence")=="q6_aligned" and challenged(a)


def spread(array):
    m=np.median(array)
    return float(1.4826*np.median(np.abs(array-m)))


def stripes(q,c,cam,a):
    x,y,X,Y=map(int,a["box"])
    w,h=X+1-x,Y+1-y
    if min(w,h)<8 or x-w-RADIUS<0 or X+1+RADIUS+w>q.shape[1]:
        return dict(status="outside")
    p=np.asarray(a["plane_disp"])
    med=[]
    sigma=[]
    for start in (x-w-RADIUS,x,X+1+RADIUS):
        i,j=np.ogrid[y:Y+1,start:start+w]
        local=np.s_[y:Y+1,start:start+w]
        used=reliable(q[local],c[local])
        d=q[local]*(1./64.)-cam["d_cx"]
        surface=p[2]+p[1]*(i-cam["cy"])/cam["fy"]+p[0]*(j-cam["cx"])/cam["fx"]
        delta=d-surface
        enough=used.sum(1)*2>=w
        if enough.sum()*2<h:return dict(status="sparse")
        sigma.append(spread(delta[used]))
        rows=np.full(h,np.nan)
        rows[enough]=np.nanmedian(np.where(used[enough],delta[enough],np.nan),axis=1)
        med.append(rows)
    rise=med[1]-.5*(med[0]+med[2])
    rise=rise[np.isfinite(rise)]
    if len(rise)*2<h:return dict(status="sparse")
    return dict(status="checked",rows=len(rise),width=w,height=h,offset=RADIUS,
                rise=float(np.median(rise)),scatter=spread(rise),left=sigma[0],right=sigma[2])


def unresolved(d):
    if d["status"]!="checked":return False
    return d["rise"]<=min(max(1./64.,d["scatter"]),max(1./64.,.5*(d["left"]+d["right"])))


def disjoint(a,b):
    return a[0]>b[2] or a[2]<b[0] or a[1]>b[3] or a[3]<b[1]


def clear(a):
    return (a["found"] and a["evidence"]=="binocular_hull" and a["pose_filter"] and
            a["occupied"]>=8 and a["elevated"]>=12 and prior_proof(a))


def valid_proof(a):
    try:
        if not prior_proof(a):return False
        note=a.get("row_test")
        if note is None:return not applies(a)
        if not isinstance(note,dict) or set(note)!={"previous","picked","stats"}:return False
        t=note["stats"]
        b=note["previous"]
        if (not isinstance(b,list) or len(b)!=4 or not all(type(v)==int for v in b) or
                not (0<=b[0]<b[2] and 0<=b[1]<b[3])):return False
        if t["status"]=="checked":
            if (set(t)!={"status","rows","height","width","offset","rise","scatter","left","right"} or
                t["offset"]!=RADIUS or t["width"]!=b[2]+1-b[0] or t["height"]!=b[3]+1-b[1] or
                not t["height"]*.5<=t["rows"]<=t["height"] or
                not math.isfinite(t["rise"]) or not all(0.<=t[k]<96. for k in ("left","right","scatter"))):
                return False
        elif t["status"] not in ("outside","sparse") or len(t)!=1:return False
        if note["picked"]=="original":
            return applies(a) and b==a["box"] and not unresolved(t)
        return (note["picked"]=="separate" and unresolved(t) and clear(a)
                and disjoint(b,a["box"]))
    except (KeyError,ValueError,TypeError,OverflowError):return False


def select(a,q,c,cam,pair):
    if not applies(a):return a
    try:
        if not prior_proof(a):raise ValueError("invalid_previous_region")
        t=stripes(q,c,cam,a)
        note=dict(stats=t,previous=list(map(int,a["box"])),picked="original")
        if not unresolved(t):return dict(a,row_test=note)
        p=np.asarray(a["plane_disp"])
        sigma=a["sigma"]
        scene,_=base(q,c,cam,(np.asarray(a["n"]),a["plane_d"],sigma))
        edges=contours(pair,q,c,cam,p,sigma)
        if not edges or len(edges)!=2:raise ValueError("no_both_eye_contours")
        alt=hull(q,c,pair,scene,p,sigma,a["support"],edges,None)
        if not alt:raise ValueError("unconfirmed_alternate")
        alt=confirm(dict(alt,kernel=a["kernel"]),q,c,cam,pair)
        if not clear(alt) or not disjoint(a["box"],alt["box"]):
            raise ValueError("no_clear_separate_surface")
        return dict(alt,row_test=dict(note,picked="separate"))
    except FAIL as exc:
        return dict(found=False,kind="visible_surface",kernel=a["kernel"],
                    reason="unresolved_rows_"+(str(exc) or type(exc).__name__))


def locate(q,conf,cam,pair):
    start=time.perf_counter()
    a=select(previous(q,conf,cam,pair),q,conf,cam,pair)
    return dict(a,ms=(time.perf_counter()-start)*1000.)
