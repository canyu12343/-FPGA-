"""Optional audited projection for movie_live/bridge.py --packed.

The driver owns preflight, version binding, the playback clock and all
authorization. Keep only descriptor references during the additional audit.
No image cache, future-plane queue, extra worker or independent clock.
"""
from pathlib import Path
from time import perf_counter
from zlib import crc32


def _planes(driver, data):
    """Exact inverse of codec.live for an already audited native exposure."""
    np, wire = driver.np, driver.wire
    pixels = np.frombuffer(data, wire.DTYPE).reshape(wire.HEIGHT, wire.WIDTH)
    # Keep the seven-byte source out of the LIVE planes, even as a base view.
    q = pixels["disp_q"].copy()
    flags = pixels["conf"] & wire.CONF_LIVE
    small = pixels["left"] >> 4
    small *= 17
    trusted = wire.reliable(q, flags)
    for a in (q, flags, trusted, small):
        a.flags.writeable = False
    return q, flags, trusted, small


def _roundtrips(driver, prefix):
    """Validate LIVE round trips without creating a single STILL observation."""
    rows = []
    for start, item, data in driver.stream(prefix):
        driver.ensure(len(rows) < len(prefix.exposures) and item is prefix.exposures[len(rows)]
                      and item.seq == len(rows)+1, "out_of_order_audit")
        live, _ = driver.decode(item, data, False, start)
        for actual, expected in zip(_planes(driver, data),
                                    (live.q, live.conf, live.trusted, live.preview), strict=True):
            driver.ensure(actual.dtype == expected.dtype and actual.flags.c_contiguous
                          and not actual.flags.writeable and driver.np.array_equal(actual, expected),
                          "different_live_projection")
        rows.append(item)
        del actual, expected, live, data
    driver.ensure(len(rows) == len(prefix.exposures) > 0, "incomplete_live_audit")
    return tuple(rows)


def _project(driver, item, data, history, start):
    """Called only after the per-exposure SHA check in the real reader."""
    wire = driver.wire
    driver.ensure(type(data) is bytes and len(data) == wire.COUNT*wire.DTYPE.itemsize
                  and crc32(data) == item.native_crc, "native_crc")
    return driver.frames(item, data, history, start, *_planes(driver, data))


class Decoder:
    """One ordered pass over exactly the descriptors audited by this instance."""
    def __init__(self, driver, prefix):
        driver.ensure(Path(driver.__file__).resolve() == Path(__file__).resolve().with_name("bridge.py"),
                      "unexpected_bridge")
        self.driver = driver
        before = perf_counter()
        self.rows = _roundtrips(driver, prefix)
        self.audit_s = perf_counter()-before
        self.index = 0

    def __call__(self, item, data, history, start):
        self.driver.ensure(self.index < len(self.rows) and item is self.rows[self.index]
                           and item.seq == self.index+1, "unverified_or_reordered_exposure")
        result = _project(self.driver, item, data, history, start)
        self.index += 1
        return result

    def summary(self):
        self.driver.ensure(self.index == len(self.rows), "incomplete_live_projection")
        return dict(reference_roundtrips=self.index, reference_roundtrip_s=self.audit_s)


def replay(suite, initial, shards, ready=None, previous=None):
    """Optional in-memory API. The CLI never imports a second bridge module."""
    if __package__:
        from . import bridge
    else:
        import bridge
    if Path(bridge.__file__).resolve() != Path(__file__).resolve().with_name("bridge.py"):
        raise ValueError("unexpected_bridge")
    return bridge.replay(suite, initial, shards, ready, previous, packed=True)
