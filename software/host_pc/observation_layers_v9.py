"""On-demand, non-exportable layers for inspecting a frozen foreground.

The display can lower its contrast threshold to show where samples exist,
or restrict the view to points that also pass an affine-neighbour check.
A display change cannot modify the frozen sample, PLY, fit or locator.
"""
from dataclasses import dataclass
from foreground_bundle_v9 import original
from surface_points_v9 import (masks,vertices,radiometry,compatible,support,np,require)


@dataclass(frozen=True)
class Layers:
    frame:dict
    region:object
    observation:np.ndarray
    weak:np.ndarray
    coherent:np.ndarray

    def select(self,frame,region,cam,mode):
        require(self.frame is frame and self.region is region,"different_display_input")
        base=region.check(frame,cam)
        if mode==0:return base,None
        if mode==1:return self.observation,self.weak
        if mode==2:return self.coherent,None
        raise ValueError("unknown_display_layer")


def inspect(frame,region,cam):
    """Validate the exact raw packet before revealing any extra pixels."""
    base=region.check(frame,cam)
    src=original(frame,frame["raw"])
    keys=("left","right","disp_q","conf")
    require(all(np.array_equal(src[k],frame[k]) for k in keys),"different_raster")
    left,right,q,c=(src[k] for k in keys)
    sl,g=masks(left,right,q,c,cam,region.location)
    measured=g["confirmed"]
    core=g["spatial"]
    stable=measured&support(q[sl],core)
    flat=compatible(left,right,q,sl,radiometry(left,right,q,c))
    dense=measured|(flat&core)
    samples=vertices(left,q,c,cam,sl,dense)
    weak=(~measured[dense])
    agree=samples[stable[dense]]
    require(np.array_equal(samples[~weak],base),"changed_baseline")
    for a in (samples,weak,agree):a.setflags(write=False)
    return Layers(frame,region,samples,weak,agree)
