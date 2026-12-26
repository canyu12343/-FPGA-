"""Fast E99 terminal verification, independent of the archived OSC9 oracle.

The six caller-supplied counters are reduced locally in pg_restore_summary
from the actual payload before any publication. None is a sender assertion.
Keep the original udp_contest_v9.certificate for older readers and for the
differential checks in verification/v19_verify/test_envelope.py.
"""
import udp_contest_v9 as wire


def decode(terminal, counters, calib_id, skew):
    packet = dict(zip(wire.KEYS, wire.CERT.unpack(terminal), strict=True))
    left, right = packet["line_l"], packet["line_r"]
    delta, flags = packet["dt_cyc"], packet["status"]
    if (min(left, right) < 16 or abs(left-right) > 4 or abs(delta) > min(left, right)
            or abs(skew) > 1 or (skew and delta*skew <= 0)):
        raise ValueError("phase")
    commit = packet["commit_ticks"]
    if (not flags & 0x8000 or not 0 < packet["loc_ticks"] <= commit
            or not 0 < packet["alert_ticks"] <= commit):
        raise ValueError("timestamp")
    packet.update(skew_lines=2*delta/(left+right),
                  alert_ms=packet["alert_ticks"]*1000/wire.CLOCK,
                  location_ms=packet["loc_ticks"]*1000/wire.CLOCK,
                  commit_ms=commit*1000/wire.CLOCK,
                  global_alert=(flags>>10) & 3,
                  sectors=[(flags>>(2*i)) & 3 for i in range(5)],
                  loc_ok=bool(flags & 0x4000), loc_error=bool(flags & 0x2000),
                  found=bool(flags & 0x1000))
    if not calib_id and ((flags & 0xfff) != 0xfff or packet["found"]):
        raise ValueError("no_metric_profile")
    if packet["loc_ok"] and packet["loc_error"]:
        raise ValueError("ccl_status")
    if packet["found"]:
        if (not packet["loc_ok"] or packet["loc_error"] or packet["z_mm"] <= 0 or
                not 0 <= packet["x0"] <= packet["x1"] < 640 or
                not 0 <= packet["y0"] <= packet["y1"] < 480):
            raise ValueError("ccl_range")
    elif any(packet[k] for k in ("x0", "y0", "x1", "y1", "x_mm", "y_mm", "z_mm")):
        raise ValueError("stale_ccl")
    bad, invalid, excluded, q, x, y = counters
    if bad:
        raise ValueError("illegal_code")
    if (invalid, excluded) != (packet["invalid"], packet["excluded"]):
        raise ValueError("point_count")
    if (q, x, y) != (packet["max_q"], packet["max_x"], packet["max_y"]):
        raise ValueError("nearest")
    return packet
