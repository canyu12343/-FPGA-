"""A new-stop proposal after a visible turn breaks long-range texture flow.

This selector may ask for one new burst. It cannot retain a revoked model,
reuse the previous observation, or attest the identity of the carton.
"""
from dataclasses import dataclass
import numpy as np

from .. import auto_pose as base
from ..auto_pose import Decision, WAIT, coverage, difference
from ..auto_pose.timeline import Timeline as OriginalTimeline


def changed_slopes(ref, obj):
    """Detect spatially differential disparity on both halves of a surface.

    Plane disparity is affine in rectified image coordinates. A different
    wall normal changes its slope, even when the median range barely moves.
    Reject one-sided outliers, a global illumination/depth offset, a narrow
    sliver, a single moving stripe and isolated rows. No inferred depth.
    """
    r, c = np.nonzero(ref.occupancy & obj.occupancy)
    if len(c) < 80:
        return frozenset()
    lo, top = int(c.min()), int(r.min())
    width, height = int(c.max())-lo+1, int(r.max())-top+1
    if width < 12 or height < 10:
        return frozenset()
    strip = (c-lo)*4 // width
    half = (r-top)*2 // height
    delta = (ref.q[r,c].astype(np.int32) - obj.q[r,c]) / 64.
    samples = {}
    for i in range(4):
        for h in range(2):
            at = (strip == i) & (half == h)
            if (np.count_nonzero(at) < 20 or len(np.unique(c[at])) < 3 or len(np.unique(r[at])) < 5):
                continue
            change = delta[at]
            samples[i,h] = (float(np.median(change)), float(np.median(c[at])))
    support = set()
    for a, b in ((0,1),(1,2),(2,3),(0,2),(0,3),(1,3)):
        for direction in (-1, 1):
            for h in range(2):
                if (a,h) not in samples or (b,h) not in samples:
                    break
                left, x0 = samples[a,h]
                right, x1 = samples[b,h]
                # A single wall may span only half of the silhouette.
                # Require opposite signed shifts on a resolved horizontal
                # lever arm, not merely one strongly moving band. Reject
                # global offsets and require the differential to clear
                # the existing 0.55 px bound *in both halves*.
                if (x1-x0 < width/6 or (right-left)*direction <= .55
                        or left*direction >= -.21 or right*direction <= .21):
                    break
            else:
                support.add((a,b,direction))
    return frozenset(support)


@dataclass
class Evidence:
    """Bounded acquisition state. Lost flow is never evidence of motion."""
    moving: int = 0
    remaining: int = 0
    anchor: object = None
    common: frozenset = frozenset()
    observations: int = 0

    def reset(self):
        self.anchor = None
        self.observations = 0
        self.common = frozenset()

    def moved(self, d):
        # Only a recent chain of checks with resolved forward/backward
        # optical flow is allowed to open a transient reacquisition window.
        self.remaining = max(self.remaining-1,0)
        if (d.features >= 7 and d.samples >= 80 and d.iou >= .47
                and 7. < d.flow_px < 999.):
            self.moving += 1
            if self.moving >= 3:
                self.remaining = 4*WAIT
        else:
            self.moving = 0
        if not self.remaining:
            self.reset()

    def confirm(self, locked, obj, d, available):
        if (not self.remaining or d.features >= 7 or d.disparity_px <= .21
                or d.iou < .47 or d.samples < 80):
            self.reset()
            return None
        modes = changed_slopes(locked, obj)
        if not modes:
            self.reset()
            return None
        relative = difference(self.anchor, obj) if self.anchor is not None else None
        if not self.common.intersection(modes) or not relative or not relative.steady:
            self.anchor = obj
            self.common = modes
            self.observations = 1
            return 'candidate'
        self.common = self.common.intersection(modes)
        self.observations += 1
        if self.observations < WAIT:
            return 'settling'
        return 'request' if available else 'busy'


class Selector(base.Selector):
    """Run the frozen baseline first. Only reconsider its uncertain state."""
    def __init__(self, cam):
        super().__init__(cam)
        self.turn = Evidence()
        self.extra = 0

    def cut(self, why):
        self.turn = Evidence()
        super().cut(why)

    def _select(self, seq, preview, q, conf, crc, available):
        old = self.locked
        observed = super()._select(seq, preview, q, conf, crc, available)
        if (old is None or observed.status not in ('candidate','settling','uncertain')
                or old is not self.locked):
            self.turn = Evidence()
            return observed
        if observed.status == 'settling':
            self.turn.reset()
            self.turn.moving = 0
            self.turn.remaining = max(self.turn.remaining-1,0)
            return observed
        # Candidate: the base just took this frame as its reference. For
        # uncertainty it dropped the candidate, so recover ONLY this frame
        # with the already verified support plane. Never open a second
        # history channel. Do not invite a new stop after an empty interval.
        if observed.status == 'candidate':
            self.turn.reset()
            self.turn.moved(difference(old, self.sample))
            return observed
        d = observed.shift
        self.turn.moved(d)
        if not self.turn.remaining or d.features >= 7:
            self.turn.reset()
            return observed
        obj = self.plane.locate(q, conf, preview)
        if obj is None:
            self.turn = Evidence()
            return observed
        step = self.turn.confirm(old, obj, d, available)
        if step is None:
            return observed
        if step != 'request':
            return Decision(seq, step, self.turn.observations, False, False, d)
        witness = coverage.collect(self.plane, obj, q, conf, base.STEP)
        self.requests.append(seq)
        self.locked, self.witness = obj, witness
        self.sample = None
        self.settled = 0
        self.extra += 1
        self.turn = Evidence()
        return Decision(seq, 'request', WAIT, True, True, d)


class Timeline(OriginalTimeline):
    def __init__(self, camera):
        super().__init__(camera)
        self.selector = Selector(camera)
