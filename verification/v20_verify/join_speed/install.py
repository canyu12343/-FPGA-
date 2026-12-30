"""One-shot receiver-side plan, after verified local review. No acquisition or I/O."""
import zlib

import numpy as np

from geometry_v11.panels import need
from geometry_v11.v20.reentry import repeatable as policy

from .geometry import Geometry


def _isolated(patch, observed, selected, voted):
    """Keep negative roof evidence unchanged, including its denominator."""
    keep = observed.copy()
    changed = False
    for face in patch.by_face:
        if 48 <= len(face) < 600:
            y, x = patch.y[face], patch.x[face]
            if np.any(selected[y, x] & ~voted[y, x]):
                return None
            if np.any(voted[y, x] & ~selected[y, x]):
                keep[y, x] &= selected[y, x]
                changed = True
    return keep if changed and policy.distributed(patch, keep) else None


def _choose(geometry, ev, trace):
    """Mirror repeatable.prospective, replacing just the two constructor calls."""
    base = geometry.original
    patch = base.patch
    voted = policy.shared(ev)
    if not policy.distributed(patch, voted):
        return base
    selected = policy.patterned(patch, ev.eyes, ev.observed[0], voted)
    promoted = 0
    for keep in ((selected, voted) if selected is not voted else (voted,)):
        if not policy.distributed(patch, keep):
            continue
        try:
            candidate = geometry.variant(keep)
        except ValueError:
            continue
        if candidate.patch.supported == patch.supported:
            trace["texture_probes"] = keep is not voted
            return candidate
        if candidate.patch.supported == [0, 1, 2]:
            promoted += 1
    if promoted != 2 or base.family != "facets" or patch.supported != [1, 2]:
        return base
    keep = _isolated(patch, ev.observed[1], selected, voted)
    if keep is None:
        return base
    try:
        candidate = geometry.variant(keep)
    except ValueError:
        return base
    after = candidate.patch
    if after.supported != patch.supported or len(after.by_face) != len(patch.by_face):
        return base
    for src, dst in zip(patch.by_face, after.by_face, strict=True):
        expected = src[keep[patch.y[src], patch.x[src]]]
        if not (np.array_equal(after.x[dst], patch.x[expected]) and
                np.array_equal(after.y[dst], patch.y[expected])):
            return base
    trace["isolated_probes"] = trace["texture_probes"] = True
    return candidate


def _stamp(chart, ev, proposal):
    planes = *ev.observed, *ev.eyes, ev.med, ev.pairs
    layouts = ((np.uint16, 2), (np.bool_, 2), (np.uint8, 2),
               (np.uint8, 2), (np.uint16, 3), (np.bool_, 3))
    if len(planes) != 6 or any(
            type(a) is not np.ndarray or a.dtype != dtype or not a.flags.c_contiguous or
            a.shape != ((3, 480, 640) if dim == 3 else (480, 640))
            for a, (dtype, dim) in zip(planes, layouts)):
        raise RuntimeError("join_layout")
    arrays = tuple((id(a), zlib.crc32(a)) for a in planes)
    solid = tuple(np.asarray(proposal[k], dtype=float).tobytes() for k in ("corners", "dims", "xyz"))
    return tuple(sorted(chart.cam.items())), proposal["method"], solid, arrays


class Prepared:
    """Use once, for exactly the same local evidence and reviewed geometry.

    Construction takes the place of current.Refit in cold_slot._restore.
    The controller retains all source/CRC/withdrawal checks between construction
    and Confirm. Consume takes the place of repeatable.prospective in Confirm.
    """
    def __init__(self, chart, ev, proposal, zones=None, *, bounded=False):
        stamp = _stamp(chart, ev, proposal)
        batch = Geometry(chart, ev.eyes, *ev.observed, proposal, bounded=bounded)
        self.engine = batch.original
        self._state = chart, ev, proposal, zones, stamp, batch

    def retire(self):
        self._state = None

    def consume(self, initial):
        state, self._state = self._state, None
        if state is None:
            raise RuntimeError("join_already_retired")
        chart, ev, proposal, zones, stamp, batch = state
        if (initial.chart is not chart or initial.evidence is not ev or initial.proposal is not proposal
                or initial.zones is not zones or initial.engine is not self.engine
                or stamp != _stamp(chart, ev, proposal)):
            raise RuntimeError("join_owner_changed")
        trace = initial.trace
        need(trace.get("local_certified") is True, "uncertified_tracking")
        need(trace.get("floor_observed") is True and trace.get("refinement") == "refine",
             "missing_discovery_receipt")
        return _choose(batch, ev, trace)
