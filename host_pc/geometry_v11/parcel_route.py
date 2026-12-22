"""Current-exposure routing. Never promote an unverified back or carry a previous fit."""
from . import carton_now,parcel_native


def needs_search(candidate):
    if candidate.get("box") or candidate["reason"] in ("dim","locator_fault"):return False
    # A dark/oblique box may not form a bright connected component. The full
    # search also considers a 3-D wall. Do not override a failed lid/solid test.
    return not candidate.get("plane") or candidate["reason"]=="weak_rims"


def choose(candidate,alternate):
    if not needs_search(candidate):return candidate
    if alternate.get("box") or not candidate.get("plane"):
        return dict(alternate,engine="python_search",native_reason=candidate["reason"])
    return dict(candidate,search_reason=alternate["reason"])


def solve(meta,raw):
    candidate=parcel_native.analyze(meta,raw,2)
    if not needs_search(candidate):return candidate
    alternate=carton_now.analyze(meta,carton_now.decoded(raw))
    return choose(candidate,alternate)
