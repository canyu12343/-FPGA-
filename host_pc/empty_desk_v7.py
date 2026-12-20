"""Acquire a support plane only from a separate burst of empty-table captures."""
import numpy as np
from plane_model_v7 import rays_for,select_support_plane,mad


def fit_empty_desk(frames,intr):
    if len(frames)!=8: raise ValueError("need_eight_desk_frames")
    height,width=frames[0].shape
    fx=intr["fx"]
    fb=fx*intr["baseline_mm"]
    rays=rays_for((height,width),fx,intr["fy"],intr["cx"],intr["cy"])
    params=[]
    for q in frames:
        if q.shape!=(height,width): raise ValueError("different_sizes")
        valid=(q>0)&(q<65535)
        d=q.astype('f')/64-intr["d_cx"]
        valid &= (d>fb/4500)&(d<fb/120)
        model=select_support_plane(rays,d,valid,valid.astype('f'),fb)
        support=model["mask"]
        left=support[:, :width//3].mean()
        right=support[:, -width//3:].mean()
        if support.mean()<.18 or min(left,right)<.08 or model["noise"]>.18:
            raise ValueError("insufficient_desk_coverage")
        params.append(model["p"])
    p=np.median(params,axis=0)
    anchors=rays[::max(1,height//8),::max(1,width//8)]
    spread=np.abs(anchors@(np.asarray(params)-p).T)
    if np.percentile(spread,98)>.12:
        raise ValueError("desk_not_static")
    return p


def check_desk(prior,q,intr):
    p=np.asarray(prior,dtype=float)
    if p.shape!=(3,) or not np.all(np.isfinite(p)):
        raise ValueError("bad_plane")
    rays=rays_for(q.shape,intr['fx'],intr['fy'],intr['cx'],intr['cy'])
    d=q.astype("f")/64-intr['d_cx']
    z=rays@p
    delta=d-z
    valid=(q>0)&(q<65535)&(z>0)&(np.abs(delta)<.35)
    # Check independent horizontal regions. A front face must not replace the desk.
    h,w=q.shape
    for col in (slice(0,w//3),slice(-w//3,None)):
        mask=valid[:,col]
        values=delta[:,col][mask]
        if mask.mean()<.08 or abs(np.median(values))>.10 or mad(values)>.16:
            raise ValueError("desk_moved_or_occluded")
    return p
