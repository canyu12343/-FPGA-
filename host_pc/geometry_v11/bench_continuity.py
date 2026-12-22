"""Report an automatic stream only after distinct, spatially consistent detections.

The per-exposure reader can measure a replacement object as soon as it arrives.
A stream must first acknowledge loss of the old target. Store only a projected
center and corner coordinates to test association. Never pool sizes or depth.
"""
import numpy as np
from . import panels,follow,warm_bench
from .panels import need


def image_points(box,cam):
    corners=np.asarray(box["corners"],float)
    need(corners.shape==(8,3) and np.isfinite(corners).all() and np.min(corners[:,2])>0.,
         "invalid_corners")
    return np.stack([panels.project(corners,cam,e) for e in (0,1)])


def compatible(previous,new):
    # Unordered vertices allow an equivalent desk basis to exchange labels.
    # Keep the same 12-pixel maximum change used by the pose solver.
    d=np.linalg.norm(previous[:,:,None,:]-new[:,None,:,:],axis=-1)
    return bool(max(np.max(np.min(d,axis=1)),np.max(np.min(d,axis=2)))<=12.)


class Confirm:
    """Call once per processed exposure, including failures. No late emissions."""
    def __init__(self,cam,origin):
        self.cam=dict(cam)
        self.origin=dict(origin)
        self.last=dict(origin)
        self.points=None
        self.closed=False

    def apply(self,value):
        key=value["frame"]
        previous,self.points=self.points,None
        need(not self.closed,"closed")
        if not follow.profile(key,self.origin):
            self.closed=True
            need(False,"profile_change")
        gap,ticks=warm_bench.interval(self.last,key)
        self.last=dict(key)
        if not value.get("box"):return value
        warm_bench.checked(value,key,self.origin)
        pts=image_points(value["box"],self.cam)
        paired=previous is not None and gap<=30 and ticks<=warm_bench.CLOCK and compatible(previous,pts)
        self.points=pts
        if paired:return dict(value,associated=True)
        return dict(frame=key,empty=self.origin,box=None,reason="confirm_target",associated=False,
                    route="pending",ms=value.get("ms"),inherited_dimensions=False,accuracy_verified=False)
