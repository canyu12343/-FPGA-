"""Three observations of the same parcel. Never combine their image coordinates.

Caller confirms identity, upright edge, physical stream, disjoint observations.
Only full, already accepted cuboids are legal. A measurement summary cannot
be used as a live pose, point map, current distance or a new measured frame.
"""
from dataclasses import dataclass
import numpy as np
from ..panels import need
from ..optics.projective import Pose

COUNT=3


@dataclass(frozen=True)
class Measurement:
    spans: tuple
    facing: tuple
    distance: float

    @classmethod
    def read(cls,model,cam):
        need(isinstance(model,dict) and "dims" in model and
             model.get("method") in ("top","facets","walls") and
             model.get("accuracy_verified") is False,"only_accepted_cuboids")
        p=Pose.read(model["corners"],cam)
        order=np.array([1,2,0] if p.side[1]>=p.side[2] else [2,1,0])
        dims=p.side[order]
        xyz=p.center-np.array([.5*cam["baseline_mm"],0.,0.])
        distance=float(np.linalg.norm(xyz))
        orientation=abs(p.axes[order]@xyz/distance)
        need(np.allclose(dims,model["dims"]) and np.isclose(distance,model["rig_range_mm"])
             and np.isclose(np.linalg.norm(orientation),1.) and
             np.isclose(np.prod(dims)/1000.,model["volume_cm3"]),"inconsistent_shape")
        return cls(tuple(dims.tolist()),tuple(orientation.tolist()),distance)


def compare(items):
    """Report marginal spans, repeatability and pose diversity, not a CI."""
    need(len(items)==COUNT,"three_views_required")
    dims=np.stack([a.spans for a in items])
    normals=np.stack([a.facing for a in items])
    ranges=np.array([a.distance for a in items])
    need(np.isfinite(dims).all() and np.isfinite(normals).all() and
         np.isfinite(ranges).all() and min(ranges)>0. and np.min(dims)>0. and
         np.allclose(np.linalg.norm(normals,axis=1),1.),"invalid_observation")
    angle=float(np.rad2deg(np.arccos(np.clip(np.min(normals@normals.T),-1.,1.))))
    factor=float(ranges.max()/ranges.min())
    spread=dims.max(0)/dims.min(0)-1.
    med=np.median(dims,axis=0)
    pairwise=bool(np.all(spread<=.08))
    diverse=angle>=15. or factor>=1.20
    reason="different_shapes" if not pairwise else "similar_pose" if not diverse else ""
    record=dict(compatible=pairwise,contrast=diverse,ok=not reason,reason=reason,
                angle_deg=angle,ratio=factor,span_pct=(spread*100.).tolist(),
                accuracy_verified=False,repeat_only=True)
    if not reason:
        record.update(median_mm=med.tolist(),low_mm=dims.min(0).tolist(),high_mm=dims.max(0).tolist(),
                      median_volume_cm3=float(np.prod(med)/1000.))
    return record
