"""Stationary rear rim measurement using actual FPGA disparity on both sides of the rim.

A printed stripe inside a box top is often the strongest photometric edge in
both cameras. At such a stripe the measured horizontal plane continues.
The back rim must instead separate a supported near strip from a more distant
surface. Only measured binocular edges can be selected. No dimensions,
distance labels, scene identifiers or past estimates enter these functions.
"""
import numpy as np
from udp_contest_v9 import reliable
from . import panels as p, measure as m, field_support, facet_edges as edge, upright
from .panels import need


def sample(frames,cam,P,Q,w,n,dist):
    """Intersect each rectified pixel ray with the proposed plane in disparity space."""
    mid=.5*(P+Q)
    need(float(mid@n)<0. and dist>0.,"roof_not_visible")
    line=P+np.linspace(.085,.915,71)[:,None]*(Q-P)
    points=line+dist*w
    need(np.min(points[:,2])>0,"behind_camera")
    uv=p.project(points,cam)
    tangent=uv[-1]-uv[0]
    span=float(np.linalg.norm(tangent))
    need(span>24.,"insufficient_rim_span")
    normal=np.array([tangent[1],-tangent[0]])/span
    outward=(uv-p.project(line,cam))@normal
    if np.median(outward)<0:normal=-normal;outward=-outward
    need(np.min(outward)>6.,"unresolved_roof")
    # One and two footprints of the native 11x11 final matching kernel.
    offset=np.arange(-9,21)
    ix,iy=np.rint(uv[:,None]+offset[:,None]*normal).astype(int).transpose(2,0,1)
    h,width=frames[-1]["disp_q"].shape
    valid=(ix>=0)&(iy>=0)&(ix<width)&(iy<h)&(offset[None,:]>-outward[:,None]+1.)
    ix=ix.clip(0,width-1);iy=iy.clip(0,h-1)
    ray=p.rays(np.stack([ix.ravel(),iy.ravel()],axis=1),cam).reshape((*ix.shape,3))
    pred=cam["fx"]*cam["baseline_mm"]*((ray@n)/(P@n))
    q=np.stack([f["disp_q"][iy,ix] for f in frames])
    c=np.stack([f["conf"][iy,ix] for f in frames])
    diff=q.astype(float)/64.-cam["d_cx"]-pred
    usable=valid&reliable(q,c)&((c&192)==192)&(pred>0.)
    return diff,usable,offset


def strips(error,ok,offset):
    """A vote is a column, not a raw pixel count. Unknown is never a depth drop."""
    planar=(ok&(abs(error)<=.8)).sum(0)>=2
    behind=(ok&(error<-1.5)).sum(0)>=2
    before=planar[:,(offset>=-9)&(offset<=-2)].any(1)
    continuation=planar[:,(offset>=3)&(offset<=10)].any(1)
    outside=behind[:,(offset>=5)&(offset<=20)].any(1)
    bins=np.minimum(np.arange(len(before))*5//len(before),4)
    both=sum(np.any(before[bins==i]) and np.any(outside[bins==i]) for i in range(5))
    return dict(inside=float(before.mean()),continued=float(continuation.mean()),
                outside=float(outside.mean()),bins=int(both))


def credible(x):
    return x["inside"]>=.20 and x["continued"]<=.16 and x["outside"]>=.30 and x["bins"]>=3


def choose(frames,cam,peaks,P,Q,w,n):
    need(len(frames)==8,"eight_native_frames_required")
    candidates=[]
    for k,(dist,score,coverage) in enumerate(peaks):
        if coverage<.36:continue
        try:err,ok,offset=sample(frames,cam,P,Q,w,n,dist)
        except m.NUMERIC:continue
        checks=[strips(err[s],ok[s],offset) for s in (slice(4),slice(4,None))]
        if all(credible(a) for a in checks):
            candidates.append((k,checks))
    need(candidates,"no_physical_transition")
    index,checks=candidates[0]
    if len(candidates)>1:
        shifts=[np.linalg.norm(p.project(P+w*peaks[j][0],cam)-p.project(P+w*peaks[index][0],cam))
                for j,_ in candidates[1:]]
        need(max(shifts)<=1.5,"multiple_physical_rims")
    return index,dict(index=index,candidates=len(peaks),qualified=len(candidates),
                     strongest_mm=float(peaks[0][0]),selected_mm=float(peaks[index][0]),halves=checks)


def data8(frames):
    eyes=tuple(np.rint(np.mean([f[k] for f in frames],axis=0,dtype=np.float32)).astype("u1")
               for k in ("left","right"))
    return (*eyes,*m.planes(frames[-1])[2:])


def solve(frames,cam):
    (n,b,_,v),sd,report=field_support.estimate(frames,cam)
    table=(n,b,p.tangent(n),v)
    data=data8(frames)
    proof={}
    def selector(*args):
        idx,stats=choose(frames,cam,*args)
        proof.clear()
        proof.update(stats)
        return idx
    failures=[]
    for candidate in upright.depth(data,cam,table,sd):
        try:
            box,info=edge.proposal(data,cam,candidate,"ridge",rear_selector=selector)
            # Keep both endpoint Q6 checks, including the existing occlusion tests.
            for f in (frames[0],frames[-1]):edge.assess(box,m.planes(f),cam,table,sd)
        except m.NUMERIC as exc:
            failures.append(str(exc)[:64])
            continue
        return dict(box=box,checks=info,transition=proof,floor=report,
                    accuracy_verified=False,inherited_dimensions=False)
    raise ValueError(failures[0] if failures else "no_upright_panel")
