"""Explicit opt-in build and parity tests. No scene file access."""

from pathlib import Path
import sys
from unittest import TestCase, main
from time import perf_counter
from statistics import median
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "software/host_pc"))
from geometry_v11.v20 import slot_project as proj, wire


def source():
    a = np.empty((720, 1280), wire.DTYPE)
    y, x = np.ogrid[:720, :1280]
    a["left"] = (y * 3 + x * 5) % 256
    a["raw_left"] = 29
    a["raw_right"] = 129
    a["right"] = 13
    q = a["disp_q"]
    q[:] = (x * 915 + y * 33) % 6144
    q[::7, ::3] = 65535
    q[0, :4] = [6143, 0, 1, 65535]
    a["conf"] = (x + 9 * y) % 256
    return a


def ref(raw):
    a = np.frombuffer(raw, wire.DTYPE).reshape(720, 1280)
    q = a["disp_q"].copy()
    c = a["conf"] & wire.CONF_LIVE
    p = (a["left"] >> 4) * 17
    m = wire.reliable(q, c)
    n = wire.COUNT
    return (
        q,
        c,
        m,
        p,
        n - np.count_nonzero((q > 0) & (q < 6144)),
        n - np.count_nonzero(m),
    )


class TestProject(TestCase):
    def test_exact(self):
        data = source().tobytes()
        out = proj.convert(data)
        reference = ref(data)
        self.assertEqual(out[4:], reference[4:])
        for actual, want in zip(out[:4], reference[:4]):
            self.assertEqual((actual.shape, actual.dtype), (want.shape, want.dtype))
            self.assertTrue(actual.flags.c_contiguous and not actual.flags.writeable)
            self.assertTrue(np.array_equal(actual, want))

    def test_last_pixel_illegal(self):
        a = source()
        for value in (6144, 64535, 65534):
            a["disp_q"][-1, -1] = value
            with self.assertRaisesRegex(ValueError, "illegal_code"):
                proj.convert(a.tobytes())

    def test_truncated_mutable_or_extra(self):
        data = source().tobytes()
        for bad in (data[1:], data + b"a", bytearray(data), None):
            with self.assertRaises(ValueError):
                proj.convert(bad)

    def test_no_private_fields(self):
        a = source()
        current = proj.convert(a.tobytes())
        for k in ("raw_left", "raw_right", "right"):
            a[k] ^= 255
        a["conf"] ^= 255 - wire.CONF_LIVE
        a["left"] ^= 15
        after = proj.convert(a.tobytes())
        for x, y in zip(current, after):
            self.assertTrue(np.array_equal(x, y))


def timing():
    sample = source().tobytes()
    cost = {ref: [], proj.convert: []}
    for j in range(24):
        for f in (ref, proj.convert)[:: 1 if j % 2 == 0 else -1]:
            t = perf_counter()
            f(sample)
            cost[f].append((perf_counter() - t) * 1000)
    print(
        "Median projection only (ms)",
        {f.__name__: round(median(times), 4) for f, times in cost.items()},
    )


if __name__ == "__main__":
    if "--build" in sys.argv:
        sys.argv.remove("--build")
        print("PROJECTION", proj.build())
    if "--timing" in sys.argv:
        sys.argv.remove("--timing")
        timing()
    main()
