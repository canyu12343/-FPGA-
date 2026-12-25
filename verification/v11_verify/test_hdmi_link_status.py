"""Host and board indications cannot substitute for a signal at the panel."""
import struct
from hdmi_link_status import describe, counters


def path(port, kind, connected, active):
    words = [0]*18
    words[7], words[9], words[15], words[17] = port, kind, int(connected), int(active)
    return struct.pack("<18I", *words)


def test():
    internal = path(4, 0x80000000, True, True)
    external = path(7, 5, False, False)
    result = describe([internal, external])
    assert result["hdmi_detected"] == 0 and result["hdmi_targets"] == 1
    result = describe([internal, path(7, 5, True, False), path(7, 5, True, True)])
    assert result["hdmi_active"] == result["hdmi_detected"] == result["hdmi_targets"] == 1
    assert result["screen_verified"] is False
    result = describe([internal, path(6, 10, True, True)])
    assert result["other_external_types"] == [10] and result["hdmi_detected"] == 0
    assert counters([], {})["status_count"] == 0
    s = dict(kind="status", hdmi_init=True, hdmi_error=False, preview=True,
             pipeline=True, link_gate=True)
    log = counters([s, dict(kind="commit"), s], {"crc_error": 1})
    assert log["status_count"] == log["hdmi_init"] == 2 and log["hdmi_error"] == 0
    assert log["screen_verified"] is False and log["status_crc"] is False
    assert log["commit_count"] == 1 and log["uart_crc_errors"] == 1
    print("PASS alternate display routes, no sink, no status, unverified panel")


if __name__ == "__main__":
    test()
