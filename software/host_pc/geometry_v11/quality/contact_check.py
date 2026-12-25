"""A paired check of actual contact or two standing sides on a static burst.

The ordinary six-plane result remains distinguishable. Inputs have to
qualify for a measured hull before any correction. No file access.
"""
from .. import measure,field_corner,field_rim
from ..optics import native
from . import contact,static_review,slabs,visibility


def check(raw,cam,support,initial,reviewed):
    """Align with the same solver, then check the actual visibility again."""
    if "dims" not in reviewed:
        return reviewed,dict(applied=False,kind="none",reason=reviewed.get("reason","missing_views"))
    method=initial["method"]
    if method not in ("facets","top"):
        return reviewed,dict(applied=False,kind="none",reason="different_geometry")
    fast=native.connect()
    chart=(native.Chart if fast else field_corner.Chart)((support["normal"],support["height_mm"]),cam)
    if fast:
        observation=native.Evidence(raw)
        eyes,data=observation.eyes,observation.observed
    else:
        eyes,data=field_rim.data8(raw)[:2],field_corner.observed(raw)
    kind="two_walls" if method=="facets" else "contact"
    try:
        base=slabs.preparation(chart,eyes,*data,initial,photometry=False)
        if method=="facets":
            updated=contact.wall_pair(base)
            info=dict(turn=updated["angle_fit"]["turn"])
        else:
            pose=contact.pg.Pose.read(reviewed["corners"],cam)
            x=contact.inspect(base,pose,*data)
            updated=contact.refit(base,reviewed,x,"support")
            info=dict(delta_mm=updated["height_adjustment_mm"],support=updated["contact"])
        visibility.check(raw,cam,updated)
        measure.geometry(updated["dims"],updated["corners"],cam,updated["xyz"])
    except measure.NUMERIC as exc:
        return reviewed,dict(applied=False,kind=kind,reason=str(exc)[:72])
    return updated,dict(applied=True,kind=kind,**info)


def reconstruct(raw,cam,support,initial):
    reviewed=static_review.solve(raw,cam,support,initial)
    updated,meta=check(raw,cam,support,initial,reviewed)
    return updated,reviewed,meta
