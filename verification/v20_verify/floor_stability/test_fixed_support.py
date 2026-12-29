"""Small synthetic tilted planes, with the shared numerical CPU test backend."""
import ctypes as ct
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/"floor_balance"), str(HERE.parent/"real_rim")]
if __name__ == "__main__":
    import memory_guard as mem
    mem.LIMIT = 180*mem.MiB
    mem.restrict()
    mask, system = ct.c_size_t(), ct.c_size_t()
    if (not mem.kernel.GetProcessAffinityMask(mem.this, ct.byref(mask), ct.byref(system))
            or not mem.kernel.SetProcessAffinityMask(mem.this, ct.c_size_t(mask.value & -mask.value))):
        raise ct.WinError()

from test_balanced import np, cv2, CAM, equations, native, ground, scene
import fixed_support as fixed


def layers():
    # Two intersecting static planes. Each exposure repeats the same Q6 words.
    y, x = np.indices((CAM["height"], CAM["width"]))
    d = 22.+.5*(x-CAM["cx"])/CAM["fx"]+15.*(y-CAM["cy"])/CAM["fy"]
    codes = np.rint(64.*(d+CAM["d_cx"])).astype("u2")
    codes += np.rint(64.*np.maximum(0., .022*(84-y))).astype("u2")
    med = np.stack([codes]*3)
    pairs = np.ones_like(med, bool)
    med.flags.writeable = pairs.flags.writeable = False
    return SimpleNamespace(med=med, pairs=pairs)


class Stability(unittest.TestCase):
    def setUp(self):
        backend = patch.object(native, "equations", equations)
        backend.start()
        self.addCleanup(backend.stop)

    def test_clean_plane_and_provider(self):
        ev, log = scene(), {}
        ref = ground.fit(ev, CAM, .1)[1]
        _, result = fixed.fit(ev, CAM, .1, numeric=ground, log=log)
        self.assertEqual(set(ref), set(result))
        self.assertAlmostEqual(result["height_mm"], ref["height_mm"], places=4)
        self.assertEqual(result["split_error_px"], [0., 0.])
        self.assertEqual(log["reason"], "ok")
        self.assertTrue(all(type(v) in (float, int, str) for v in log.values()))
        for k in (0, 1, 2):
            self.assertLess(log[f"slot{k}_last_change"], 1.e-4)

    def test_identical_masks(self):
        ev, log = layers(), {}
        legacy = fixed.explain(ev, CAM)
        self.assertEqual(legacy["half_gap_px"], 0.)
        self.assertEqual(legacy["population_px"], 0.)
        self.assertEqual(legacy["start_px"], 0.)
        self.assertEqual(legacy["paired_code_abs_shift_px"], 0.)
        self.assertEqual(legacy["drift_px"], legacy["self_px"])
        self.assertGreater(abs(legacy["self_px"]), 1.e-4)
        chart, value = fixed.fit(ev, CAM, 0., log=log)
        self.assertEqual(value["split_error_px"], [0., 0.])
        self.assertLess(log["slot0_fixed"], log["slot0_rays"])
        def error(obj):
            p = -obj.n*(CAM["fx"]*CAM["baseline_mm"]/obj.h)
            return np.max(abs(fixed._corners(ev, CAM)@(p-[.5, 15., 22.])))
        old, meta = ground.fit(ev, CAM, 0.)
        self.assertAlmostEqual(legacy["max_error_px"], max(meta["split_error_px"]))
        self.assertLess(error(chart), error(old))
        self.assertLess(error(chart), .05)

    def test_partial_foreground_and_extrapolation(self):
        # The upper-left patch is a different surface with four strong reads
        # in the first half, none in the second. Full votes require four reads.
        ev = scene()
        y, x = np.indices(ev.med.shape[1:])
        obstruction = (y < 87) & (x < 95)
        q = ev.med.copy()
        q[:2, obstruction] += 42
        q[2, obstruction] = 65535
        pairs = np.broadcast_to((y >= 90) & (x >= 100), q.shape).copy()
        pairs[:2, obstruction] = True
        q[~pairs] = 65535
        ev = SimpleNamespace(med=q, pairs=pairs)
        with self.assertRaisesRegex(ValueError, "inconsistent_floor"):
            ground.fit(ev, CAM, 0.)
        legacy = fixed.explain(ev, CAM)
        self.assertGreater(legacy["max_error_px"], legacy["limit_px"])
        self.assertGreater(legacy["unpaired"], 0)
        log = {}
        _, value = fixed.fit(ev, CAM, 0., log=log)
        self.assertGreaterEqual(log["slot0_max_hull_gap_px"], 100.)
        self.assertAlmostEqual(value["height_mm"], CAM["fx"]*CAM["baseline_mm"]/
                               np.linalg.norm([.5, 15., 22.]), delta=.02)

    def test_one_half_extra_layer(self):
        ev, log = scene(extra=True), {}
        legacy = fixed.explain(ev, CAM)
        actual = ground.fit(ev, CAM, 0.)[1]
        self.assertAlmostEqual(legacy["max_error_px"], max(actual["split_error_px"]))
        self.assertAlmostEqual(legacy["self_px"]+legacy["start_px"]+legacy["population_px"],
                               legacy["drift_px"])
        _, value = fixed.fit(ev, CAM, 0., log=log)
        self.assertLess(max(value["split_error_px"]), max(actual["split_error_px"]))
        self.assertEqual(log["slot0_fixed"], log["slot2_fixed"])

    def test_conflicting_or_missing_evidence(self):
        ev = scene(split=1.125)
        with self.assertRaisesRegex(ValueError, "too_few_floor_returns|inconsistent_floor"):
            fixed.fit(ev, CAM, 0.)
        with self.assertRaisesRegex(ValueError, "moved_surface"):
            fixed.fit(ev, CAM, 1.01)
        with self.assertRaisesRegex(ValueError, "sparse_confirmed_floor"):
            fixed.fit(SimpleNamespace(med=ev.med, pairs=np.zeros_like(ev.pairs)), CAM, 0.)
        with self.assertRaisesRegex(ValueError, "inconsistent_floor"):
            fixed.fit(scene(split=.625), CAM, 0.)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    try:
        unittest.main()
    finally:
        print(mem.peak())
