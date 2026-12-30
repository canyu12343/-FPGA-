"""Read-only starting advice from the current verified live cube.

Called on demand by the local viewer. Never registers a stop, extends the
series lifetime, reads a still report or touches the camera/raw payload.
"""
import math
import time

from ...panels import need
from ...quality.replicate import Measurement
from ...studio.tracking import allowed
from . import suggest


def current(stream, *, same_walls=False, placement=False):
    need(not placement or same_walls, "placement_requires_printed")
    started = time.perf_counter()
    meta, payload = stream.head(timeout=0.)
    del payload
    need(meta and meta.get("origin") == "hardware" and meta.get("live") is True
         and meta.get("capture_class") == 42 and meta.get("accuracy_verified") is False
         and meta.get("confidence_layout") == "axes_r4_q6_v11"
         and len(meta["luma"]) == 2 and 0. <= meta["age_ms"] < 200., "missing_live")
    allowed(meta)
    t, solid = meta["frame"], meta.get("solid") or {}
    need(t["epoch"] == 99 and solid.get("state") == "live"
         and meta["tracking"].get("volume") is True
         and solid["frame"] == t["id"] and solid["crc"] == t["crc"]
         and solid["support"] >= 2 and not solid.get("pose") and not solid.get("facet"),
         "no_live_cube")
    box, cam = solid["box"], meta["cam"]
    need(box["fresh"] is True and box["hidden_inferred"] is True and "facet" not in box
         and all(type(k) is int and 0 <= k <= 0xffffffff for k in
                 (t["id"], t["crc"], t["generation"], t["cal"], solid["initial"], meta["rx_generation"]))
         and meta["key"] == f'{t["id"]:08x}-{int(t["tick"]):016x}-{t["crc"]:08x}',
         "stale_live_cube")
    shape = Measurement.read(box, cam)
    extra = {}
    if same_walls:
        from . import printed
        route, cue = printed.start(box["corners"], cam, shape)
        extra["printed_start"] = route
        if placement and route == "absent":
            # Try a bounded search in this request only. A projected pose is
            # never returned as an opening angle, observation or measurement.
            from . import approach
            # Keep the work inside both the original 200 ms age limit and
            # the six-frame agreement window at 42 Hz. Slow calls abstain.
            until = started + max(0., min(130., 190. - meta["age_ms"]) / 1000.)
            hint = approach.after_absent(box["corners"], cam, shape,
                                         expired=lambda: time.perf_counter() >= until)
            if hint is not None:
                extra["placement"] = hint
    else:
        cue = suggest(box["corners"], cam, shape)
        need(cue is not None, "no_starting_angle")
    work = 1000.*(time.perf_counter()-started)
    age = meta["age_ms"]+work
    need(math.isfinite(age) and age < 200., "expired_advice")
    if placement:
        # The browser clocks the whole POST, including this interval.
        # It may deduct ONLY this overlap, never the on-wire delay.
        extra["planning_ms"] = work
    # Browser must match the same tracked seed, camera and current pose.
    # Send neither a frame payload nor a reusable measurement/session token.
    return dict(phase="position", setup=cue, total=0, frame=t, initial=solid["initial"],
                age_ms=age, rx_generation=meta["rx_generation"], capture_class=42,
                diagnostic_only=True, metric_authorized=False, accuracy_verified=False,
                anchor=dict(dims=box["dims"], corners=box["corners"]), **extra)
