"""Does a fully observed, isolated cuboid actually end at its proposed outline?

The border guard handles truncation close to a picture edge. This additional
test looks *outside* both upright silhouettes anywhere in the image. A
printed stripe on a single sheet can pass a local corner test while both
farther lateral bands still meet the same sheet.
"""
from types import SimpleNamespace
import numpy as np
from ..joint import current,lines
from ..optics import native
from .. import field_corner,field_rim
from ..panels import need


def ribbons(vertices,cam,code,valid):
    """Nearest raw pixel at each sampling point. No padding or interpolation of Q6."""
    q=np.asarray(code)
    need(q.shape==valid.shape and q.ndim==2,"missing_native_evidence")
    h,w=q.shape
    v=np.asarray(vertices,dtype=float)
    uv=lines.projection(v,cam)[0]
    centre=uv.mean(axis=0)
    fb=cam["fx"]*cam["baseline_mm"]
    # The two patches start beyond the 7x7 descriptor, 11x11 correlation
    # window and median footprint. Each band covers eight normal offsets.
    offsets=np.arange(11,27)
    bands=[]
    for a,b,envelope in lines.visible(v,cam):
        if not envelope or a^b!=1:continue
        p=uv[a]
        step=uv[b]-p
        length=np.linalg.norm(step)
        need(length>6.,"unresolved_outer_edge")
        normal=step[[1,0]]*[1.,-1.]/length
        if normal@(p-centre)<0.:normal=-normal
        # Only the middle half. Avoid top/bottom folds and the contact shadow.
        fraction=np.linspace(.25,.75,max(8,int(length*.5)))
        samples=p+fraction[:,None]*step
        d=fb*((1.-fraction)/v[a,2]+fraction/v[b,2])+cam["d_cx"]
        loc=np.rint(samples[:,None,:]+offsets[:,None]*normal).astype(int)
        x,y=loc.transpose(2,0,1)
        ok=(x>=3)&(x<w-3)&(y>=3)&(y<h-3)
        y=y.clip(0,h-1)
        x=x.clip(0,w-1)
        obs=q[y,x].astype(float)/64.
        inside=ok&valid[y,x]&(obs>0.)&(obs<96.)&(x-obs>=3.)
        # Any *closer* layer also contradicts an isolated parcel in the
        # available free space. Allow half a pixel at the farther side.
        forward=inside&(obs>=d[:,None]-.5)
        def per_side(mask):
            patches=mask.reshape(len(mask),2,-1)
            return patches.mean(axis=(0,2)).tolist()
        mass=per_side(forward)
        rows=forward.reshape(len(forward),2,-1).mean(axis=2)
        spans=[float(np.mean(rows[:,i]>=.5)) for i in range(2)]
        bands.append(dict(edge=[int(a),int(b)],usable=per_side(inside),near=mass,
                          extent=spans,continues=bool(min(mass)>.5 and min(spans)>.5)))
    return bands


def observations(raw):
    if native.connect():
        ev=native.Evidence(raw)
        return ev.eyes,ev.observed
    return field_rim.data8(raw)[:2],field_corner.observed(raw)


def examine(model,cam,eyes,data,*,refit=None):
    """Require the same local depth and line tests for a static or moving seed."""
    c=np.asarray(model["corners"],float)
    q,stable=data
    if refit is None:
        lines.extract(eyes,c,cam,3.25)
        selected=current.Patches(SimpleNamespace(cam=cam),c,q,stable,model["method"]).supported
    else:
        need(np.array_equal(refit.start,c) and refit.family==model["method"],"unrelated_refit")
        selected=refit.patch.supported
    margin=ribbons(c,cam,q,stable)
    need(len(margin)==2,"unresolved_silhouette")
    return dict(supported=list(map(int,selected)),bands=margin,
                clear=not all(r["continues"] for r in margin))


def outside(model,cam,data):
    """Moving the edges of a checked model can expose a different exterior."""
    info=ribbons(model["corners"],cam,*data)
    need(len(info)==2,"unresolved_silhouette")
    # A nearer object next to just one side is possible. The independent
    # interior occlusion and border tests still apply in that case.
    need(not all(row["continues"] for row in info),"object_continues")
    return info


def check(model,cam,eyes,data,*,refit=None):
    info=examine(model,cam,eyes,data,refit=refit)
    need(info["clear"],"object_continues")
    return info
