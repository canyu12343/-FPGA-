"""Static second look. Release an adjusted hull only with native stereo support.

The input has already passed detection. This stage cannot create a missing
object, infer hidden thickness from a single face, or change a disparity.
"""
import numpy as np
from .. import field_corner,field_rim,measure
from ..optics import native
from ..panels import need
from . import slabs,visibility


def evaluate(sys):
    """A bounded face update needs both axes of evidence and lower robust cost."""
    pose=sys.seed
    native_before=float(np.median(abs(sys.data.error(pose.points(),sys.chart.cam))))
    def cost(pose):
        r,j,w,s=sys.jac(pose,1.,0.)
        return float(np.sum((w*s)**2*(np.hypot(1.,r/s)-1.)))
    before=cost(pose)
    need(np.count_nonzero(sys.data.counts)>=2,"few_supported_planes")
    adjusted=sys.solve()
    v=np.array(adjusted["corners"])
    updated=slabs.pg.Pose.read(v,sys.chart.cam)
    after=cost(updated)
    need(after<=before+1.e-8,"no_reprojection_gain")
    need(adjusted["shift"]<=4. and
         np.max(abs(np.log(updated.side/pose.side)))<=np.log(1.08),"outside_local_basin")
    need(adjusted["native_px"]<=min(.28,native_before+.045),"weak_depth_support")
    support=dict(tiles=sys.data.counts,before=native_before,after=adjusted["native_px"],
                 contour_shift_px=adjusted["shift"],objective=[before,after])
    return adjusted,support


def solve(raw,cam,plane,proposal):
    """The original estimates and the status of the second look remain distinguishable."""
    if "dims" not in proposal:return proposal
    visibility.check(raw,cam,proposal)
    chart=field_corner.Chart((plane["normal"],plane["height_mm"]),cam)
    if native.connect():
        evidence=native.Evidence(raw)
        eyes=evidence.eyes
        observed=evidence.observed
    else:
        eyes=field_rim.data8(raw)[:2]
        observed=field_corner.observed(raw)
    try:
        sys=slabs.preparation(chart,eyes,*observed,proposal,photometry=False)
        adjusted,support=evaluate(sys)
    except measure.NUMERIC as exc:
        # Preserve the independently accepted initial measurement, with its
        # identity and a visible explanation that no refinement was released.
        return dict(proposal,review=dict(applied=False,reason=str(exc)[:72]))
    visibility.check(raw,cam,adjusted)
    return dict(adjusted,review=dict(applied=True,checks=support))
