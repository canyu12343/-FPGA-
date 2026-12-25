"""Stationary object check when a remote part of either image changes.

This is a separate opt-in discovery path. It never changes a sensor plane
or hides a frame from the full-frame stationary test. Dynamic support is
excluded before fitting. A candidate touching the excluded footprint is
subsequently vetoed, even if it fits perfectly.
"""
from dataclasses import dataclass
import hashlib
import cv2
import numpy as np
from .. import grid_cache
from ..optics import bootstrap, native, support
from ..panels import need

HEIGHT,WIDTH=480,640


def footprint(eye,reference):
    """Same overlapping 6x6 test and two-pixel pitch as burst.change."""
    need(eye.shape==reference.shape==(HEIGHT,WIDTH) and
         reference.dtype==eye.dtype==np.uint8,"unexpected_eye")
    delta=cv2.subtract(eye,reference,dtype=cv2.CV_16S)
    z=cv2.boxFilter(delta,cv2.CV_32F,(6,6),normalize=True)[3:-2:2,3:-2:2]
    sparse=z[::3,::3]
    center=float(np.median(sparse))
    sigma=1.4826*float(np.median(abs(sparse-center)))
    err=abs(z.astype("f8")-center)/(9.*max(1.,sigma))
    hot=err>1.
    valid=float(err.max(initial=0.,where=~hot))
    return max(abs(center)/4.,float(err.max())),max(abs(center)/4.,valid),hot


def union(frames,name):
    shape=(HEIGHT,WIDTH)
    regions=np.zeros(shape,np.uint8)
    total=retained=0.
    end=np.ascontiguousarray(frames[-1][name])
    for f in frames[:-1]:
        peak,ok,hot=footprint(np.ascontiguousarray(f[name]),end)
        need(ok<=1.,"global_lighting_change")
        total=max(total,peak)
        retained=max(retained,ok)
        regions[3:-2:2,3:-2:2]|=hot
    # Include the full sample and a one-pixel halo around its boundary.
    return total,retained,cv2.dilate(regions,np.ones((9,9),"u1"))


class Rays:
    """Project changing raw pixels to every potentially affected stereo ray."""
    def __init__(self,grid):
        need(type(grid) is bytes and len(grid)==41*31*8,"grid_bytes")
        lookup=grid_cache.Plan(grid)
        need(lookup.digest==hashlib.sha256(grid).hexdigest(),"grid_plan")
        self.signature=lookup.digest
        self.words=lookup.plan.reshape(HEIGHT,WIDTH,2)
        indices=(self.words>>8)
        usable=(self.words!=0xffffffff)
        need(np.all(indices[usable]<(HEIGHT-1)*WIDTH-1),"grid_address")
        self.index=np.where(usable,indices,0).astype(np.int32)
        self.usable=usable

    def project(self,hot,eye):
        need(hot.shape==(HEIGHT,WIDTH) and eye in (0,1),"motion_grid")
        # Four bilinear source taps. Conservatively keep even zero weights.
        i=self.index[...,eye]
        a=hot.ravel()
        return ((a[i]|a[i+1]|a[i+WIDTH]|a[i+WIDTH+1])!=0)&self.usable[...,eye]


@dataclass
class Zones:
    maximum: float
    retained: float
    excluded: np.ndarray

    def trace(self):
        return dict(maximum=round(self.maximum,4),kept=round(self.retained,4),
                    excluded=int(self.excluded.sum()))

    def disjoint(self,model):
        # Protect the full projected hull and its exterior checks in BOTH
        # views. Index only the portions of the image where a ray exists.
        for key in ("left","right"):
            poly=np.asarray(model[key],float)
            need(poly.shape==(8,2) and np.isfinite(poly).all() and (poly>=0.).all() and
                 (poly<=[639.,479.]).all(),"clipped_hull")
            silhouette=np.zeros((HEIGHT,WIDTH),np.uint8)
            cv2.fillConvexPoly(silhouette,cv2.convexHull(np.rint(poly).astype("i")),1)
            padded=cv2.dilate(silhouette,np.ones((57,57),"u1"))
            need(not np.any(padded&self.excluded),"motion_at_object")

    def evidence(self,frames):
        ev=native.Evidence(frames)
        # Keep the *measurements* immutable. Intersect all three confidence
        # masks, floor votes and final body votes before they enter any fit.
        mask=self.excluded
        ev.pairs[:,mask]=False
        ev.pool[:,mask]=0
        ev.observed[1][mask]=False
        return ev


def inspect(frames,rays):
    need(len(frames)==8 and isinstance(rays,Rays),"motion_inputs")
    return exclusions(frames,rays)


def exclusions(frames,rays):
    need(len(frames) in (2,8) and isinstance(rays,Rays),"motion_inputs")
    left,right=union(frames,"raw_left"),union(frames,"raw_right")
    total=max(left[0],right[0])
    if len(frames)==2 and total<=1.:return None
    need(total>1.,"globally_static")
    a,b=rays.project(left[2],0),rays.project(right[2],1)
    need((a|b).mean()<.08,"broad_motion")
    # A Q6 sample is referenced to the left eye. A difference in the right
    # eye can affect left samples anywhere from zero through D95. The
    # extra halo covers Census, median and ZNCC windows. Aggregation can
    # propagate further, so terminal observations are checked independently.
    blocked=cv2.dilate(b.astype("u1"),np.ones((1,96),"u1"),anchor=(95,0))
    blocked|=a
    protected=cv2.dilate(blocked,np.ones((29,29),"u1")).astype(bool)
    need(protected.any() and protected.mean()<.22,"broad_motion")
    return Zones(total,max(left[1],right[1]),protected)


def discover(frames,cam,rays,*,zones=None):
    regions=inspect(frames,rays) if zones is None else zones
    ev=regions.evidence(frames)
    chart,_=support.fit(ev,cam,regions.retained)
    roof=bootstrap.solve.shot(lambda:bootstrap.lid(chart,ev))
    walls=bootstrap.solve.shot(lambda:bootstrap.pairs(chart,ev,frames))
    model=bootstrap.inference.select(
             bootstrap.solve.combine(dict(reason="no_reference"),roof),walls)
    need("dims" in model,model.get("reason","missing_views"))
    regions.disjoint(model)
    return model,chart,ev,regions
