"""Try to falsify a cuboid on the original, unfilled hardware samples.

Two independent counterexamples matter. A box cannot be cut short while
the same front surface continues past an alleged side. Nor is a visible
front surface consistent with a connected, nearer object obscuring it.
The checks here only veto a hypothesis, they never supply a dimension.
"""
import cv2
import numpy as np
from .. import panels
from ..joint import lines
from ..panels import need
from udp_contest_v9 import reliable


def depths(raw,x,y):
    """Median and support of actual Q6 samples at the requested sites."""
    q,c=(np.stack([f[key][y,x] for f in raw]) for key in ("disp_q","conf"))
    ok = reliable(q,c)
    order = np.sort(np.where(ok,q,np.uint16(65535)),axis=0)
    count = ok.sum(0)
    index = np.maximum(0,(count-1)//2)
    v = np.take_along_axis(order,index[None],axis=0)[0]
    return v.astype("f")/64., count>=len(raw)//2


def silhouette(raw,cam,v,p):
    """Challenge both outer verticals away from top and floor contact."""
    center = p.mean(0)
    scale = cam["fx"]*cam["baseline_mm"]
    summary = []
    h,w=raw[0]["disp_q"].shape
    for i,j,outer in lines.visible(v,cam):
        if not outer or i^j!=1:continue
        along = p[j]-p[i]
        length = np.linalg.norm(along)
        need(length>6.,"unresolved_outer_edge")
        n = np.array([along[1],-along[0]])/length
        if (p[i]-center)@n<0:n=-n
        t = np.linspace(.17,.83,31)
        edge = p[i]+t[:,None]*along
        steps = np.array([6.,9.,12.,15.,18.,21.])
        probe = np.rint(edge[:,None,:]+steps[:,None]*n).astype(int)
        x,y=probe.transpose(2,0,1)
        inside=(x>1)&(x<w-2)&(y>1)&(y<h-2)
        d,good=depths(raw,x.clip(0,w-1),y.clip(0,h-1))
        # The disparity of a projected straight edge is affine in image coordinates.
        predicted=cam["d_cx"]+scale*((1.-t)/v[i,2]+t/v[j,2])
        # No more than half a pixel of unexplained recession. In addition
        # to a continuation this includes a real foreground occluder.
        present=good&inside&(d>=predicted[:,None]-.5)
        runs=(present.sum(1)>=np.maximum(3,inside.sum(1)*.66)) & present[:,2:].any(1)
        stats=dict(edge=[int(i),int(j)],obstructed=float(runs.mean()),
                   coverage=float(inside.mean()),depth=float(predicted.mean()),
                   outside_support=float((good&inside).mean()))
        summary.append(stats)
    return summary


def intrusion(raw,cam,v,p):
    normals,_=lines.basis(v)
    faces=lines.facing(v,cam)
    h,w=raw[0]["disp_q"].shape
    fb=cam["fx"]*cam["baseline_mm"]
    summary=[]
    for k,bit in enumerate(lines.BITS):
        if not faces[:,k].any():continue
        a,b=lines.BITS[lines.BITS!=bit]
        first=bit if faces[1,k] else 0
        idx=first+np.array([0,a,a+b,b])
        xy=p[idx]
        start=np.floor(xy.min(0)).astype(int).clip(0,[w-1,h-1])
        xmax,ymax=np.ceil(xy.max(0)).astype(int).clip(0,[w-1,h-1])
        left,top=start
        mask=np.zeros((ymax-top+1,xmax-left+1),"u1")
        cv2.fillConvexPoly(mask,np.rint((xy-start)*32.).astype("i"),1,shift=5)
        core=cv2.erode(mask,np.ones((11,11),"u1"),borderType=cv2.BORDER_CONSTANT,borderValue=0)
        y,x=np.nonzero(core)
        if len(x)<64:continue
        u,s=x+left,y+top
        d,good=depths(raw,u,s)
        target=cam["d_cx"]+fb*(panels.rays(np.c_[u,s],cam)@normals[k])/(normals[k]@v[first])
        # Project the hypothesized surface into the other view, not along the
        # measured occluder disparity. A translated boundary creates a residual.
        r=u-target
        right=(r>=2)&(r<w-2)
        ref=raw[-1]["left"][s,u].astype("f")
        def as_map(values):
            # Bound both map dimensions even when the face fills the frame.
            return np.pad(values,(0,(-len(values))%512)).astype("f").reshape(-1,512)
        other=cv2.remap(raw[-1]["right"],as_map(r),as_map(s),cv2.INTER_LINEAR).ravel()[:len(x)]
        e=ref-other
        center=np.median(e)
        sigma=max(1.,1.4826*np.median(abs(e-center)))
        mismatch=right&(abs(e-center)>max(18.,6.*sigma))
        # Only positives, never missing codes, can prove a depth conflict.
        close=good&(d>target+np.maximum(1.25,.08*target))
        curtain=np.zeros_like(mask)
        curtain[y,x]=close
        near=cv2.morphologyEx(curtain,cv2.MORPH_CLOSE,np.ones((5,5),"u1"))
        count,labels,stats,_=cv2.connectedComponentsWithStats(near,8)
        strongest=0.
        conflict=0.
        span=0.
        if count>1:
            major=1+np.argmax(stats[1:,cv2.CC_STAT_AREA])
            member=labels[y,x]==major
            strongest=float((member&close).mean())
            area=cv2.dilate((labels==major).astype("u1"),np.ones((15,15),"u1"))
            conflict=float((mismatch&(area[y,x]!=0)).mean())
            span=float(max(stats[major,2]/mask.shape[1],stats[major,3]/mask.shape[0]))
        summary.append(dict(face=k,area=len(x),observed=float(good.mean()),near=float(close.mean()),
                            mismatch=float(mismatch.mean()),component=strongest,span=span,
                            adjacent=conflict))
    return summary


def diagnose(raw,cam,model):
    need(len(raw)==8,"burst_required")
    v=np.asarray(model["corners"],float)
    need(v.shape==(8,3) and np.isfinite(v).all() and v[:,2].min()>0.,"invalid_hull")
    p=panels.project(v,cam)
    return dict(sides=silhouette(raw,cam,v,p),interior=intrusion(raw,cam,v,p))


def check(raw,cam,model):
    r=diagnose(raw,cam,model)
    need(not any(side["obstructed"]>.50 for side in r["sides"]),"side_depth_continues")
    need(not any(a["span"]>.38 and a["component"]>.025 and
                 a["adjacent"]>.005 for a in r["interior"]),"nearer_occluder")
    return r
