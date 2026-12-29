"""Synthetic miniatures only. No movie, model fitting or real receipts."""
from io import BytesIO
from hashlib import sha256
import json
from types import SimpleNamespace
import unittest
from zlib import crc32

if __package__:
    from . import probe
else:
    import probe
from probe import np, access
from geometry_v11.v20 import extent, wire


def scene():
    p = extent.Occupancy.__new__(extent.Occupancy)
    p.f, p.d0 = 80., 8.
    p.l, p.h, p.margin, p.t, p.height = -20., 20., 10., -20., 40.
    p.basis = np.eye(3)
    y, x = np.mgrid[:64, :128]
    c = dict(fx=80., fy=60., cx=64., cy=32., d_cx=.25)
    p.s = SimpleNamespace(step=4, cam=c, eyes=(x.astype("f"), (x+.5*y).astype("f")))
    p.data = (np.repeat([-20., -16., 16., 20.], 4), np.tile([-13., -5., 4., 12.], 4),
              np.full(16, 8.))
    return p


def frames():
    f = np.zeros((8, 64, 128), dtype=wire.DTYPE)
    f["disp_q"] = 528
    f["conf"] = 2
    f.flags.writeable = False
    return f


def artificial(p, peaks):
    x = np.arange(-40., 40., .25)
    z = np.zeros_like(x)
    e, a = z.copy(), z.copy()
    for u, strong in peaks.items():
        e[x == u], a[x == u] = (40., 50.) if strong else (1., 3.)
    p.slab = lambda: (x, z, e, a, z, z)


class Probe(unittest.TestCase):
    def test_wrong_request_or_scope(self):
        e = dict(generation=1, issued=35, first=39, last=49, seal=129, retired=None,
                 incomplete=False, stationary=True)
        doc = dict(binding=dict(suite="movie_a", frame_count=132, full_movie=False,
                                ready=None, shards=list(range(6))),
                   decoder=access.audit.PIPELINE,
                   hands_free=dict(fast_still=True, rebin=False, session=dict(events=[e])),
                   audit=[dict(visit=1, first=39, eligible=False,
                               reason="no_supported_transition", solver_ms=None)],
                   delivered=[dict(generation=1, issued=35, first=39, last_live=49, released=129)])
        self.assertEqual(access.request(doc), tuple(range(39, 47)))
        for target, key, bad in ((e, "first", 38), (e, "stationary", False),
                                 (doc["binding"], "suite", "movie_b"),
                                 (doc["binding"], "frame_count", 154),
                                 (doc["hands_free"], "rebin", True),
                                 (doc["delivered"][0], "released", 128)):
            old = target[key]
            target[key] = bad
            with self.assertRaises(ValueError):
                access.request(doc)
            target[key] = old
        with self.assertRaisesRegex(ValueError, "receipt_sha256"):
            access.audit.parse(b"{}", access.SEAL)

    def test_slot_checks_whole_bytes_but_decodes_only_requested(self):
        rows = [bytes([i])*7 for i in range(11)]
        raw = b"".join(rows)
        seen = []
        def run(data, live_error=0):
            return access._take(BytesIO(data), 7, [5, 6], sha256(raw).hexdigest(),
                                list(map(crc32, rows)), [crc32(r)+live_error for r in rows],
                                lambda row: seen.append(row) or crc32(row))
        self.assertEqual(run(raw), rows[5:7])
        self.assertEqual(seen, rows[5:7])
        for data in (raw[:-1], raw+b"!", b"!"+raw[1:], raw[:35]+b"!"+raw[36:]):
            with self.assertRaises(ValueError):
                run(data)
        with self.assertRaisesRegex(ValueError, "wrong_exposure"):
            run(raw, 1)

    def test_real_ends_and_descriptive_second_side(self):
        for peaks, expected in (({}, "left"), ({-20: True}, "right"), ({20: True}, "left"),
                                ({-20: True, 20: True}, None)):
            p = scene()
            artificial(p, peaks)
            sides = probe.scores(p)
            self.assertEqual(probe.verify_scores(p, sides), expected)
            self.assertEqual([s["passes"] for s in sides], [x in peaks for x in (-20, 20)])

    def test_occupancy_veto_on_either_side(self):
        for k, u in enumerate((-14., 14.)):
            p = scene()
            artificial(p, {u: True})
            result = probe.diagnose(p, frames())
            json.dumps(result, allow_nan=False)
            s = result["sides"][k]
            self.assertEqual(s["diagnosis"], "best_removed_by_support")
            self.assertFalse(s["before_support"]["in_support"])
            self.assertEqual(s["foreground"]["first_robust_pair"], 0)
            self.assertEqual(s["before_support"]["u"], u)
            self.assertGreater(s["before_support"]["score"], .18)
            self.assertEqual(result["sides"][1-k]["diagnosis"],
                             "below_threshold_even_before_support")

    def test_virtual_to_rectified_and_native_confidence(self):
        p = scene()
        v = np.array([-4., 0., 4.])
        left, right, row, _ = probe.project(p, -20., v)
        np.testing.assert_allclose([left, right, row], [[44.]*3, [35.75]*3, [29., 32., 35.]])
        for eye, pred in enumerate((left, right+.5*row)):
            z = p.image(eye, -20., v[:, None], p.d0)
            np.testing.assert_allclose(z[:, 0], pred)
        f = frames().copy()
        f["conf"][:3, 29, 44] = 0x12  # five valid, but only one in first half
        f["disp_q"][:4, 32, 44] = 65535
        f["disp_q"][:1, 35, 44] = 0
        report = probe.native(p, f, -20., np.repeat(v, 2))
        self.assertEqual((report["sites"], report["observations"], report["in_range"],
                          report["reliable"], report["repeat_5_and_2_each"]), (3, 24, 19, 16, 1))
        self.assertAlmostEqual(report["disparity_minus_projection_px"], 0.)
        self.assertEqual(probe.native(p, f, -200., v), dict(sites=0))

    def test_actual_slab_no_depth_interpolation(self):
        p = scene()
        p.s.eyes = tuple(np.zeros((64, 128), "f") for _ in range(2))
        report = probe.diagnose(p, frames())
        self.assertEqual(report["first_failed"], "left")
        for s in report["sides"]:
            self.assertEqual(s["best"]["score"], 0.)
            self.assertEqual(s["projection"]["columns"][2]["native_left"]["usable_fraction"], 1.)


if __name__ == "__main__":
    unittest.main()
