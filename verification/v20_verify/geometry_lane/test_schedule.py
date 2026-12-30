"""Equivalence at the full sealed plan boundary. Synthetic observations only."""

import sys
from dataclasses import replace
from pathlib import Path
from unittest import TestCase, main

SUITE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(SUITE/'fast_freeze'), str(SUITE/'early_review')]
import test_equal as ref
from geometry_v11.v20.geometry_lane import fit
from geometry_v11.v20 import early_solver


def run(v, parallel=False, check=lambda: None):
    return fit.freeze(v, confirmed=True, same_support=True, stats={},
                      parallel=parallel, checkpoint=check)


class Fit(TestCase):
    def test_two_pass_and_transfer(self):
        visits = ref.printed()
        for omit in (False, True):
            if omit:
                visits = [replace(v, check=tuple(ref.np.full_like(a,129) for a in v.check))
                          for v in visits]
            reference = early_solver.freeze(visits, confirmed=True, same_support=True,
                                            parallel=False)
            for concurrent in (False, True):
                plan = run(visits, concurrent)
                self.assertEqual(plan.payload, reference.payload)
                self.assertEqual(plan.digest, reference.digest)
                self.assertEqual(plan.unpack()['fits']['linked']['transfer'],
                                 'unlinked_prints' if omit else 'ok')

    def test_plain_geometry(self):
        # Bare geometry fixtures have no images at all. Retain the actual
        # image shape and provide featureless eyes to the reference too.
        visits = [replace(v, train=tuple(ref.np.full_like(a, 129) for a in v.train))
                  for v in ref.printed()]
        expected = early_solver.freeze(visits, confirmed=True, same_support=True)
        self.assertEqual(expected.payload, run(visits).payload)
        self.assertFalse(expected.unpack()['fits']['linked']['candidates'])

    def test_inputs_and_abort(self):
        v = ref.fixture()
        with self.assertRaisesRegex(ValueError,'three_static'):
            run(v[:2])
        with self.assertRaisesRegex(ValueError,'reused'):
            run(v[:2]+v[:1])
        counter = [0]

        def check():
            counter[0] += 1
            if counter[0] == 3:
                raise RuntimeError('revoked')
        with self.assertRaisesRegex(RuntimeError,'revoked'):
            run(v, True, check)
        self.assertEqual(counter[0], 3)


if __name__ == '__main__':
    main()
