"""Bounded, numerical decision trace for registered workstation trials.

A rejection reported while discovering can describe a prior attempt. It is
never interpreted as a new loss. The original profiler owns all acceptance
decisions, live/frame identity checks, timing and distinct frame counts.
"""
from collections import deque

from ...v19.throughput import Profile as Base

STATES = ("unknown", "waiting", "discovering", "checking", "live", "lost",
          "unavailable", "facets")
REASONS = ("none", "other", "settling", "confirming", "old_segment",
           "motion_at_object", "motion_near_object", "broad_motion",
           "nearer_occlusion", "lost_second_surface", "different_surface",
           "changed_surface", "inconsistent_floor", "not_a_new_frame",
           "stale_result", "insufficient_support", "low_light",
           "missing_exposure", "no_exposure", "no_target", "mixed_window",
           "different_profile", "no_strong_pixels", "discontinuity")
# One small integer per analysed frame. No arbitrary exception text.
STATE = {value: i << 5 for i, value in enumerate(STATES)}
REASON = {value:i for i,value in enumerate(REASONS)}
REASON.update({None:0, "":0})


class Profile(Base):
    def __init__(self):
        super().__init__()
        self.decisions = deque(maxlen=self.pc.maxlen)

    def result(self, f, meta, marks):
        super().result(f, meta, marks)
        solid = meta.get("solid", {})
        state, reason = solid.get("state"), solid.get("reason")
        high = STATE.get(state, 0) if type(state) is str else 0
        low = REASON.get(reason, 1) if type(reason) is str or reason is None else 1
        self.decisions.append(high | low)

    def scalar_trace(self):
        trace = super().scalar_trace()
        if len(trace["analysed"]) != len(self.decisions):
            raise ValueError("missing_decision_stamp")
        trace["decision_v20"] = dict(schema=1, states=list(STATES), reasons=list(REASONS),
                                      packed=bytes(self.decisions).hex())
        return trace


def verified(trace):
    """Join by the original analyser order. Never infer a missing decision."""
    data = trace.get("decision_v20")
    if data is None:
        return None
    if (type(data) is not dict or data.get("schema") != 1 or data.get("states") != list(STATES)
            or data.get("reasons") != list(REASONS) or type(data.get("packed")) is not str
            or len(data["packed"]) != 2*len(trace["analysed"])):
        raise ValueError("bad_decision_schema")
    codes = bytes.fromhex(data["packed"])
    if len(codes) != len(trace["analysed"]):
        raise ValueError("bad_decision_count")
    visible = {i for _, i in trace["cuboid"]}
    if len(visible) != len(trace["cuboid"]):
        raise ValueError("repeated_cuboid_stamp")
    result = {}
    for (_, i), code in zip(trace["analysed"], codes, strict=True):
        upper, lower = code >> 5, code & 31
        if (i in result or upper >= len(STATES) or lower >= len(REASONS)
                or (STATES[upper] == "live") != (i in visible)):
            raise ValueError("inconsistent_decision")
        result[i] = STATES[upper], REASONS[lower]
    if not visible <= result.keys():
        raise ValueError("unanalysed_model")
    return result
