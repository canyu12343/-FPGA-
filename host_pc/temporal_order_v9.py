"""Static burst diagnostic. Select one observed code. Never invent a disparity.

A conventional upper order statistic has a signed quantization bias when
the vote count is even. Compare the closest *observed* code to the mean
of the central inliers. Both policies have exactly the same invalid mask.
The current frame must support either result.
"""
import numpy as np
from temporal_v7 import fuse_depth


def select(q,upper):
    if q.dtype!=np.uint16 or q.shape!=(8,*upper.shape) or upper.dtype!=np.uint16 or upper.ndim!=2:
        raise ValueError("static_order_format")
    observed=(q>0)&(q<6144)
    if not ((q==65535)|observed).all():raise ValueError("illegal_raw_depth")
    active=upper!=65535
    inlier=observed&(np.abs(q.astype("i4")-upper.astype("i4"))<=16)
    count=inlier.sum(axis=0,dtype="i4")
    if not ((~active)|((count>=6)&inlier[-1]&(q==upper).any(axis=0))).all():
        raise ValueError("unobserved_median")
    # Remove one minimum and one maximum. Use integer distances to the
    # rational centre, ties go to the latest supporting observation.
    kept=np.where(inlier,q,0).astype("i4")
    total=kept.sum(axis=0,dtype="i4")-kept.max(axis=0)-np.where(inlier,q,65535).min(axis=0).astype("i4")
    best=np.full(upper.shape,1<<26,dtype="i4")
    pick=upper.copy()
    for i in range(8):
        error=np.abs(kept[i]*(count-2)-total)
        take=active&inlier[i]&(error<=best)
        np.copyto(pick,q[i],where=take)
        np.copyto(best,error,where=take)
    evidence=observed&(np.abs(q.astype("i4")-pick.astype("i4"))<=16)
    result=np.where(active&evidence[-1]&(evidence.sum(0)>=6),pick,upper)
    if not np.array_equal(active,result!=65535) or np.any(active&~(q==result).any(0)):
        raise ValueError("static_order_identity")
    return result


def experiment(views,q):
    # The existing motion veto and eligibility mask always run first.
    pair,motion,base=fuse_depth(views,q,return_pair=True)
    return pair,motion,base,select(q,base)
