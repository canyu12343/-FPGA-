"""Admission of an entirely new E99 burst after a trusted withdrawal.

Only scalar identities cross the boundary. The receive generation, unlike a
worker token, survives a skipped analysis. A new camera/receiver lineage
starts with its own certified eight-frame ring.
"""
from dataclasses import dataclass

from ..panels import need
from ..studio import cadence


def identities(ring, retained, stamp, eye_keys):
    """Include the eyes of frames the UI coalesced but the solver will see."""
    out = []
    for f in ring:
        receipt = retained.get(f["crc32"])
        if receipt is None:
            out.append(eye_keys(f))
        else:
            need(receipt.session == stamp.session and
                 (receipt.number, receipt.tick) == (f["frame_id"], f["certificate"]["tick"]),
                 "reused_receipt")
            out.append(receipt.eyes)
    return tuple(out)


@dataclass(frozen=True)
class Boundary:
    stamp: object
    crcs: frozenset
    eyes: tuple

    def later(self, stamp, rate):
        if self.stamp.session != stamp.session:
            return True
        span = (stamp.number - self.stamp.number) & 0xffffffff
        ticks = (stamp.tick - self.stamp.tick) & 0xffffffffffffffff
        return span >= 8 and cadence.interval(ticks, span, rate)

    def check(self, stamp, ring, eyes, rate):
        # cadence.order() has already checked each clock and the common
        # profile. Check both ends here as well as individual eye identities.
        need(len(ring) == len(eyes) == 8 and self.later(stamp, rate), "not_after_withdrawal")
        need(all(((stamp.number - f["frame_id"]) & 0xffffffff) == 7-i
                 and (f["cfg_epoch"], f["calib_id"], f["generation"]) == stamp.session[:3]
                 for i, f in enumerate(ring)), "cross_restart_window")
        need((ring[-1]["crc32"], ring[-1]["certificate"]["tick"], eyes[-1]) ==
             (stamp.crc, stamp.tick, stamp.eyes), "wrong_burst_end")
        if self.stamp.session == stamp.session:
            gap = (ring[0]["frame_id"] - self.stamp.number) & 0xffffffff
            ticks = (ring[0]["certificate"]["tick"] - self.stamp.tick) & 0xffffffffffffffff
            need(cadence.interval(ticks, gap, rate), "cross_restart_window")
        need(self.crcs.isdisjoint(f["crc32"] for f in ring), "repeated_restart_exposure")
        for old, new in zip(zip(*self.eyes), zip(*eyes), strict=True):
            need(set(old).isdisjoint(new), "repeated_restart_eye")
