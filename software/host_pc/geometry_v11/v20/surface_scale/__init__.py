"""Experimental, single-burst diagnostic. Never authorizes a measurement."""
import numpy as np

from ... import measure
from ...panels import need
from ..floor_single.geometry import Contact
from . import corners, criterion


def trials(frames, cam, base, state, validate, matcher):
    """An empty dict denotes an abstention, including failed baseline models.

    The replay injects the pinned, label-free landmarks module. Only stereo
    image arrays, masks, d_cx and descriptor arrays reach the matcher.
    """
    info = dict(rechecked=False)
    try:
        need(state is not None and "dims" in base, "no_anchor")
        need(state.trace.get("floor_observed") is True and state.chart.cam == cam, "no_floor")
        need(state.zones is None and 0. <= state.trace["motion"] <= 1., "nonstatic_view")
        corners.exposures(frames, state.evidence)
        geom = Contact.build(cam, state.chart.n, state.chart.h, base)
        surface = corners.Surface(geom)
        info.update(normal=geom.n.tolist(), height_mm=geom.h, axes=sorted(surface.views))
        scale = criterion.estimate(surface, frames, matcher, info)
        info.update(factor=scale, rechecked=True)
        model = criterion.proposal(geom, scale)
        approved = validate(model)
        need(isinstance(approved, dict) and approved.get("accuracy_verified") is False
             and "reason" not in approved and all(
                 k in approved and np.allclose(approved[k], value, atol=1.e-7, rtol=0.)
                 for k, value in model.items()), "unverified_geometry")
        info.update(reason="used")
        return dict(points=approved), info
    except measure.NUMERIC as exc:
        info.update(reason=str(exc)[:80] or "refused")
        return {}, info


def estimate(frames, cam, base, state, validate, matcher):
    """Unchanged baseline on any physical or original validation failure."""
    proposals, info = trials(frames, cam, base, state, validate, matcher)
    return proposals.get("points", base), info
