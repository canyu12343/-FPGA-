"""Experimental VGA comparison. No cross-burst state, label or camera update."""
import numpy as np

from ... import measure
from ...panels import need
from . import photometry
from .geometry import Contact

RAW = ("contact", "photo")


def trials(frames, cam, base, state, validate):
    """Two independent raw proposals. Each must pass the original release callback."""
    models, info = {}, dict(methods={}, factors={}, optical={}, supported=False)
    try:
        need(state is not None and "dims" in base, "no_anchor")
        need(state.trace.get("floor_observed") is True and state.chart.cam == cam, "no_floor")
        need(state.zones is None and 0. <= state.trace["motion"] <= 1., "nonstatic_view")
        ev = state.evidence
        need(len(frames) == 8 and all(f.shape == (480, 640) and not f.flags.writeable
                                      for f in frames)
             and all(ev.items[t] is frames[k] for t, k in enumerate((7, 3, 7)))
             and ev.med.shape == ev.pairs.shape == (3, 480, 640)
             and ev.med.dtype == np.uint16 and ev.pairs.dtype == bool, "different_exposure")
        geom = Contact.build(cam, state.chart.n, state.chart.h, base)
        info["plane"] = geom.describe()
    except measure.NUMERIC as exc:
        info["methods"] = dict.fromkeys(RAW, str(exc)[:80] or "bad_input")
        return models, info
    # The contact-only arm is computed even if no texture is available.
    for arm in RAW:
        try:
            floor = 1.
            if arm == "photo":
                floor = photometry.estimate(frames, ev, base, cam, geom.n, geom.h, info["optical"])
                info["supported"] = True
            info["factors"][arm] = geom.factor(floor)
            candidate = geom.proposal(floor)
            approved = validate(candidate)
            need(isinstance(approved, dict) and "dims" in approved
                 and approved.get("accuracy_verified") is False
                 and np.allclose(approved["corners"], candidate["corners"], rtol=0., atol=1.e-7),
                 "unverified_geometry")
            models[arm] = approved
            info["methods"][arm] = "used"
        except measure.NUMERIC as exc:
            info["methods"][arm] = str(exc)[:80] or "unverified"
    return models, info


def estimate(frames, cam, base, state, validate):
    """Return exactly the input model if the optical arm has no approved result."""
    proposals, info = trials(frames, cam, base, state, validate)
    return proposals.get("photo", base), info
