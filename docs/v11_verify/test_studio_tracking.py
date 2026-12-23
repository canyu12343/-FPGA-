"""Frame ownership, negative cases and two-eye boundary revalidation."""
from test_field_lab import rectangle, cv2, np, require
from geometry_v11.studio import tracking as tk
from geometry_v11.studio.stream import Stream, Rates
from types import SimpleNamespace
import time


def fake(t, cam, seed, gen=1):
    return dict(frame=dict(id=t, tick=str(t*900000), epoch=97, cal=456, generation=gen, crc=t),
                cam=cam, dt=.4, hw=seed, rx_generation=gen, loc_ok=True, loc_error=False,
                dark=False, dim=False)


def run():
    cv2.setNumThreads(1)
    data, cam, seed = rectangle()
    tr = tk.Tracker()
    for i in range(26):
        state = tr.update(fake(i, cam, seed), data)
        require(state["stable"] == (i >= 2), "unconfirmed face or dropped current evidence")
    require(abs(state["plane"]["observed"][0]-250.) < 1., "wrong projection")
    for missing in [(data[0], data[1]*0, *data[2:]), (*data[:2], data[2]*0, data[3]),
                    (*data[:3], np.zeros_like(data[3]))]:
        for i in range(5):
            state = tr.update(fake(26+i, cam, seed), data)
        require(state["stable"], "failed to reacquire")
        require("plane" not in tr.update(fake(31, cam, seed), missing), "stale observation")
    for changes in [dict(dim=True), dict(dt=-1.1), dict(loc_ok=False), dict(loc_error=True)]:
        for i in range(5):
            tr.update(fake(i, cam, seed), data)
        require(not tr.update(dict(fake(5, cam, seed), **changes), data)["stable"], "invalid certificate")
    for i in range(9):
        tr.update(fake(i, cam, seed), data)
    require(not tr.update(fake(9, cam, seed, 2), data)["stable"], "across reset")
    require(not tr.update(fake(10, cam, seed, 2), data)["stable"], "across reset")
    require(tr.update(fake(11, cam, seed, 2), data)["stable"], "new observation")
    require(not tr.update(fake(11, cam, seed, 2), data)["stable"], "replay changed vote")
    a = tk.fit(data, cam, seed)[0]
    require(not tk.agree(a, dict(a, observed=[250., 115.])), "accepted print")
    b = np.asarray(a["right"])
    require(not tk.agree(a, dict(a, right=(b+[5., 1.]).tolist())), "inconsistent right eye")
    # The front end is forbidden from retrieving old RGB/depth across epoch changes.
    fake_rx = SimpleNamespace(closed=False, read=lambda now: (7, (1,), 0., {}))
    pipe = Stream(fake_rx, SimpleNamespace(wire=SimpleNamespace(epoch=98)))
    fresh = dict(seconds=time.perf_counter(), raw=b"fresh")
    pipe.publish((7, fresh, dict(key="k")))
    require(pipe.head()[1] == b"fresh" and pipe.head("k", 0.) == (None, None), "delivery")
    pipe.publish((6, fresh, dict(key="k")))
    require(pipe.head()[1] is None, "rollback")
    pipe.publish((7, dict(fresh, seconds=time.perf_counter()-.4), dict(key="k")))
    require(pipe.head()[1] is None, "expired frame")
    current = Stream(fake_rx, SimpleNamespace(wire=SimpleNamespace(epoch=99),capture_class=42))
    packet = dict(fresh, seconds=time.perf_counter(), xyz8=bytes(1599*64), cfg_epoch=99,
                  xyz_count=21, xyz_crc=18, frame_id=9, crc32=7)
    current.publish((7, packet, dict(key="p")))
    header, data = current.head(with_points=True)
    require(header["xyz8"]["frame"]==9 and data==b"fresh"+packet["xyz8"],
            "new camera stream lost the paired points")
    current.publish((6, packet, dict(key="p")))
    require(current.head(with_points=True)[1] is None, "expired XYZ8 attached to new source")
    rates = Rates()
    rates.ingest([dict(certificate=dict(tick=900000*i, found=True, loc_error=False, alert_ms=31.,
                      skew_lines=.2, location_ms=32., commit_ms=35., invalid=10, excluded=23),
                      frame_id=i, seconds=i/30.) for i in (2, 3, 4, 8, 9)])
    r = rates.report()
    require(r["totals"]["missing"] == 3 and r["expected"] == 8 and
            abs(r["hardware_hz"]-30.) < 1.e-5 and r["rx_hz"] < 18., "masked gap")
    print("PASS right-eye loss, motion, validity, reset, duplicate, opacity, TTL and receiver cadence")


if __name__ == "__main__":
    run()
