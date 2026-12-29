"""Small in-memory Q6 controls. The numerical native function has a CPU surrogate."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/"real_rim"), str(HERE.parents[1]/"v19_verify")]
if __name__ == "__main__":
    import memory_guard
    memory_guard.LIMIT = 190*memory_guard.MiB
    memory_guard.restrict()

from dev_roll import np, cv2
from geometry_v11.optics import native
from geometry_v11.v20.reentry import ground
import balanced


CAM = dict(width=240, height=180, fx=215., fy=216., cx=119., cy=89.,
           baseline_mm=30., d_cx=.375)


def equations(rows, plane):
    """Same formula as normal_terms. No native DLL or filesystem access."""
    x, y, z, band, tile, region = rows.T
    tile = tile.astype(int)
    design = np.column_stack((x, y, np.ones_like(x)))
    residual = (design@plane-z)/(2.5*band)
    s = np.maximum(0., 1.-residual**2)**2
    weight = region*s/np.maximum(12., np.bincount(tile, s)[tile])
    weighted = design.T*weight
    return weighted@design, weighted@z


def scene(*, split=0., extra=False):
    y, x = np.indices((CAM["height"], CAM["width"]))
    d = 22. + .5*(x-CAM["cx"])/CAM["fx"] + 15.*(y-CAM["cy"])/CAM["fy"]
    code = np.rint(64.*(d+CAM["d_cx"])).astype("u2")
    med = np.stack([code]*3)
    pairs = np.ones_like(med, bool)
    # Disjoint constant planes. The combined upper order statistic is the
    # second half's depth, with four equal votes even in the conflict case.
    med[[0, 2]] += round(split*64)
    if extra:
        # Upper strip has four strong votes only in the first window.
        upper = y < 66
        med[:2, upper] += 23
        med[2, upper] = 65535
        pairs[2, upper] = False
    med.flags.writeable = pairs.flags.writeable = False
    return SimpleNamespace(med=med, pairs=pairs)


class FloorBalance(unittest.TestCase):
    def setUp(self):
        # Preserve support.seed/dense and every gate, replacing only the
        # compiled accumulation primitive with the formula above.
        backend = patch.object(native, "equations", equations)
        backend.start()
        self.addCleanup(backend.stop)

    def test_clean_tilted_plane(self):
        ev = scene()
        original = ground.fit(ev, CAM, 0.)[1]
        _, candidate = balanced.fit(ev, CAM, 0.)
        self.assertEqual(set(original), set(candidate))
        normal = -np.array([.5, 15., 22.])
        self.assertAlmostEqual(candidate["height_mm"], CAM["fx"]*CAM["baseline_mm"]
                               /np.linalg.norm(normal), delta=.01)
        np.testing.assert_allclose(candidate["normal"], normal/np.linalg.norm(normal), atol=2.e-5)

    def test_fixed_mass_and_signed_attribution(self):
        ev = scene(extra=True)
        log = {}
        _, new = balanced.fit_with_log(ev, CAM, .1, log)
        self.assertEqual(new, balanced.fit(ev, CAM, .1)[1])
        self.assertLess(log["fixed_unpaired_fraction"], log["legacy_seed_unpaired_fraction"])
        self.assertGreater(log["center_drift_px"], .001)
        for a, b in (("upper", "lower"), ("paired", "unpaired")):
            self.assertAlmostEqual(log[a+"_push_px"]+log[b+"_push_px"], log["corner_drift_px"], 9)
        self.assertAlmostEqual(abs(log["corner_half_px"])+abs(log["corner_drift_px"]),
                               log["max_error_px"], 10)
        self.assertLess(log["last_change"], 1.e-4)
        self.assertTrue(all(type(v) in (int, float, str) for v in log.values()))

    def test_conflict_and_vetoes(self):
        log = {}
        with self.assertRaisesRegex(ValueError, "inconsistent_floor"):
            balanced.fit_with_log(scene(split=1.125), CAM, 0., log)
        self.assertGreater(log["half_gap_px"], log["limit_px"])
        self.assertEqual(log["reason"], "inconsistent_floor")
        with self.assertRaisesRegex(ValueError, "moved_surface"):
            balanced.fit(scene(), CAM, 1.01)
        ev = scene()
        with self.assertRaisesRegex(ValueError, "sparse_confirmed_floor"):
            balanced.fit(SimpleNamespace(med=ev.med, pairs=np.zeros_like(ev.pairs)), CAM, 0.)

    def test_no_last_iterate_on_nonconvergence(self):
        design = np.vstack([np.eye(3)]*2)
        z = np.repeat([-2., 2.], 3)
        log = {}
        with self.assertRaisesRegex(ValueError, "floor_not_converged"):
            balanced._solve(np.zeros(3), design, z, np.ones(6), np.repeat([1., 1.01], 3), log)
        self.assertEqual(log["iterations"], 32)
        self.assertGreater(log["last_change"], 1.e-4)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    try:
        unittest.main()
    finally:
        print(memory_guard.peak())
