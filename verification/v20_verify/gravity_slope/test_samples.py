"""Deterministic optical cost cases, with no frames on disk."""
from pathlib import Path
import sys
import unittest

HERE = Path(__file__).resolve().parent


def cases():
    import numpy as np
    import samples
    grid = samples.optic.GRID

    class Local(unittest.TestCase):
        def test_measured_subpixel(self):
            points = np.array([-.75, -.26, .0, .0625, .33, .75, .8, 2.])
            costs = (grid[None, :]-points[:, None])**2
            q, ok = samples.local_minima(costs, np.ones(len(points), bool))
            np.testing.assert_array_equal(ok, [True]*6+[False, False])
            np.testing.assert_allclose(q[ok], points[ok], rtol=0., atol=1.e-12)

        def test_uniqueness_and_valid_support(self):
            a, b = grid**2, (grid-.75)**2
            costs = np.stack([a, np.minimum(a,b), np.minimum(a,b+1.e-7),
                              np.minimum(a,b+.03), np.zeros_like(a)])
            _, ok = samples.local_minima(costs, np.array([False, True, True, True, True]))
            np.testing.assert_array_equal(ok, [False, False, False, True, False])

        def test_bad_curve(self):
            for table in (np.zeros((1, 8)), np.full((1, len(grid)), np.nan)):
                with self.assertRaisesRegex(ValueError, 'invalid_photo_cost'):
                    samples.local_minima(table, np.array([True]))

    run = unittest.TextTestRunner().run(unittest.defaultTestLoader.loadTestsFromTestCase(Local))
    if not run.wasSuccessful():
        raise SystemExit(1)


if __name__ == '__main__':
    sys.path[:0] = [str(HERE), str(HERE.parent), str(HERE.parents[2]/'software'/'host_pc')]
    from rim_accelerate import budget
    budget.reserve()
    cases()
    print(budget.check())
