"""Use the original exposure only. The second fit cannot replace a proven front."""
from . import island_native as connected,wall_native as votes,parcel_route


def open_search(v):
    return v["reason"] not in ("occluded_carton","too_little_table") and parcel_route.needs_search(v)


def choose(first,second):
    if second["reason"]=="occluded_carton":return second
    if second.get("box") or (not first.get("plane") and second.get("plane")):
        return dict(second,native_reason=first["reason"])
    return dict(first,search_reason=second["reason"])


def solve(meta,raw):
    v=connected.camera(meta,raw)
    if not open_search(v):return v
    return choose(v,votes.camera(meta,raw))
