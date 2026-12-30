"""Optional one-shot reuse of a locally built E99 cold-slot Refit."""
import os
import weakref
import zlib

import numpy as np

from ....joint import current
from ....panels import need


def requested():
    flag = os.environ.get("PG200_SHARED_REFIT", "0")
    if flag not in ("0", "1"):
        raise RuntimeError("invalid_PG200_SHARED_REFIT")
    return flag == "1"


def _receipt(initial):
    trace = initial.trace
    need(trace.get("local_certified") is True, "uncertified_tracking")
    need(trace.get("floor_observed") is True and trace.get("refinement") == "refine",
         "missing_discovery_receipt")


def _stamp(initial):
    """Bind the reviewed hull and the six source planes across the checkpoint."""
    chart, ev, box = initial.chart, initial.evidence, initial.proposal
    engine, zones = initial.engine, initial.zones
    if (type(engine) is not current.Refit or engine.family != box["method"]
            or engine.cam != chart.cam or not np.array_equal(engine.start, box["corners"])):
        raise RuntimeError("shared_refit_wrong_model")
    planes = *ev.observed, *ev.eyes, ev.med, ev.pairs
    shape = (480, 640)
    layouts = ((np.uint16, shape), (np.bool_, shape), (np.uint8, shape),
               (np.uint8, shape), (np.uint16, (3, *shape)), (np.bool_, (3, *shape)))
    if len(planes) != len(layouts) or any(
            type(a) is not np.ndarray or a.shape != size or a.dtype != dtype or not a.flags.c_contiguous
            for a, (dtype, size) in zip(planes, layouts)):
        raise RuntimeError("shared_refit_wrong_layout")
    if zones is not None:
        planes += (zones.excluded,)
    owners = tuple(id(v) for v in (chart, ev, box, engine, zones, initial.trace, *planes))
    hull = tuple((a.shape, a.tobytes()) for a in
                 (np.asarray(box[k], float) for k in ("corners", "dims", "xyz")))
    # The receiver's observed Q6 normally aliases med[0]. Cover that range once.
    if planes[0].ctypes.data == ev.med.ctypes.data:
        planes = planes[1:]
    checks = tuple(zlib.crc32(a) for a in (*planes, engine.jac, engine.soft))
    return owners, engine.family, dict(chart.cam), chart.n.tobytes(), chart.h, hull, checks


def arm(initial):
    """Called only by cold_slot._restore after all original receiver checks."""
    if not requested():
        return
    if hasattr(initial, "_shared_refit") or "shared_refit" in initial.trace:
        raise RuntimeError("shared_refit_already_bound")
    _receipt(initial)
    # No image reference, derived cache or global registry crosses 'reviewed'.
    # On withdrawal the controller drops Initial, with no reference cycle.
    initial._shared_refit = weakref.ref(initial), _stamp(initial)
    initial.trace["shared_refit"] = "armed"


def consume(initial, choose):
    """Spend the ticket before selection, including all refusal/exception paths."""
    ticket = vars(initial).pop("_shared_refit", None)
    initial._shared_refit = None
    if ticket is None or ticket[0]() is not initial:
        raise RuntimeError("shared_refit_spent_or_wrong_owner")
    trace = initial.trace
    if trace.get("shared_refit") != "armed":
        raise RuntimeError("shared_refit_wrong_state")
    trace["shared_refit"] = "aborted"
    _receipt(initial)
    if ticket[1] != _stamp(initial):
        raise RuntimeError("shared_refit_source_changed")
    from .variants import Variants
    builder = Variants(initial)
    engine = choose(initial, builder)
    trace["shared_refit_attempts"] = builder.attempts
    trace["shared_refit"] = "selected" if engine is not initial.engine else "retained"
    return engine
