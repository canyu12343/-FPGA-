"""One contemporary optical hypothesis, proved or rejected on raw Q6.

The desk, illumination statistics, three dimensions and pose are all
estimated from this pair. No empty reference or previous measurement.
The output of this module alone is never a previously tracked box.
"""
from types import SimpleNamespace
import numpy as np
from . import (measure as m, reference, surface_fit, line_fit, desk_contrast,
               solid_wall, side_measure, visibility, table_native)
from .panels import need

ENGINE="binocular_lines"


def attach():
    return table_native.attach() and line_fit.native.attach() and line_fit.area.attach()


def orient(box,cam):
    """Permute exact vertices so width runs right and depth recedes.

    The silhouette optimizer works in table coordinates. Its first
    horizontal basis vector need not be parallel to the front wall.
    """
    points=np.asarray(box["corners"])
    center=points.mean(0)-[cam["baseline_mm"]*.5,0.,0.]
    axes=points[[1,2,4]]-points[0]
    axis=axes/np.linalg.norm(axes,axis=1)[:,None]
    normal=int(np.argmax(np.abs(axis[1:]@center)))+1
    span=3-normal
    toward=1<<normal if axis[normal]@center<0. else 0
    sign=-1. if toward else 1.
    left=1<<span if np.cross(sign*axis[normal],axis[0])@axis[span]<0. else 0
    idx=[(left|toward) ^ (j&1) ^ (((j>>1)&1)<<span) ^ (((j>>2)&1)<<normal) for j in range(8)]
    return m.geometry(box["dims"],points[idx],cam)


def solid_valid(proof,witness):
    try:
        if not desk_contrast.validated(proof,witness):return False
        if proof["basis"]!="native":return True
        if witness["kind"]=="point":
            return (witness["separated"]>=max(24,.25*witness["points"]) and
                witness["wins"]>.5*witness["separated"] and witness["cells"]>=4 and
                min(witness["rows"],witness["cols"])>=2)
        if witness["kind"]=="wall":return solid_wall.accept(witness)
        if witness["kind"]=="patches":return solid_wall.spread(witness)
        return False
    except (TypeError,ValueError,KeyError):return False


def verify(box,data,cam,scene,noise):
    """Use hardware provenance bits before evaluating a fixed solid.

    Both side limits are checked against their *local* predicted range.
    Thus an obstacle at the far end cannot be hidden by a near corner.
    """
    mask=visibility.observe(box,*data[2:],cam)
    need(visibility.valid(mask) and not visibility.blocked(mask),"occluded_carton")
    ends=side_measure.ends(box,cam,data)
    need(side_measure.exterior_ok(ends),"blocked_end")
    setup=SimpleNamespace(table=scene,noise=noise,cam=cam)
    proof,support=desk_contrast.verify(box,data,setup)
    need(solid_valid(proof,support),"no_solid")
    return dict(depth_proof=proof,solid=support,visibility=mask,exterior=ends)


def observation(data,cam,start):
    scene,noise,q,align=start
    p,stats=line_fit.solve(data[:2],scene,q,align["shift_y_px"])
    need(stats["converged"],"did_not_converge")
    need(min(stats["gains"])>0.,"weak_binocular")
    box=orient(reference.box(p,scene,cam),cam)
    proof=verify(box,data,cam,scene,noise)
    return dict(box=box,stats=stats,alignment=align,engine=ENGINE,
                accuracy_verified=False,inherited_dimensions=False,**proof)


def solve(data,cam):
    surface_fit.env.seed.check_planes(data[:2],*data[2:])
    need(data[2].shape==(480,640),"profile_change")
    return observation(data,cam,surface_fit.initialize(data,cam))
