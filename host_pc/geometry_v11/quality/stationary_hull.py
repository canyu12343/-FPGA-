"""Research only. A change outside a verified stereo hull cannot certify it.

First check all eight acquisitions with the existing motion rule. Never
replace a failure of the geometric guard on a globally stationary sample.
If the gate was changed spatially, two later native exposures must support
the same model independently before even a research result can be counted.
The caller validates stream provenance, grid, frame order and certificates.
"""
from dataclasses import dataclass
import numpy as np
from .. import burst
from ..joint import current
from ..panels import need
from ..studio import automatic
from . import scoped_motion as movement


@dataclass(frozen=True)
class Trial:
    engine: object
    proposal: dict
    anchor: object
    zones: object
    rays: object

    def challenge(self,frame):
        need(not frame.flags.writeable and frame is not self.anchor,"fresh_measurement")
        # No substitution of a previous vote. Test the proposed and the
        # newly estimated volumes against current AND previous exclusions.
        delta=movement.exclusions([self.anchor,frame],self.rays)
        if delta is not None:delta.disjoint(self.proposal)
        l,r,q,c=(np.ascontiguousarray(frame[k]) for k in ("left","right","disp_q","conf"))
        box=self.engine.update((l,r),q,c)
        for zones in (self.zones,delta):
            if zones is not None:zones.disjoint(box)
        return box


def nominate(frames,cam,rays,trace,*,local=True):
    need(len(frames)==8 and all(not r.flags.writeable for r in frames),"read_only_octet")
    motion=burst.check([(r["raw_left"].copy(),r["raw_right"].copy()) for r in frames])
    trace.update(motion=float(motion),changed=bool(motion>1.),phase="stationary")
    if motion<=1.:
        trace["phase"]="baseline_fit"
        engine,report=automatic.guarded(frames,cam,accelerated=True)
        if engine is None:
            reason=next((entry.get("reason") for entry in (report["floor"],report["unassisted"])
                if entry.get("reason")),"missing_views")
            raise ValueError(reason)
        return Trial(engine,report["unassisted"],frames[-1],None,rays)
    need(local,"moved_surface")
    trace["phase"]="motion"
    zones=movement.inspect(frames,rays)
    trace.update(zones.trace())
    trace["phase"]="localized_fit"
    model,chart,ev,_=movement.discover(frames,cam,rays,zones=zones)
    trace["phase"]="guard"
    engine=current.Refit(chart,ev.eyes,*ev.observed,model)
    automatic.confirm(frames,cam,model,engine)
    return Trial(engine,model,frames[-1],zones,rays)
