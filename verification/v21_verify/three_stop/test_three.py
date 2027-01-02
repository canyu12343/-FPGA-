"""All development labels and images are unnecessary for these tests."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'software/host_pc'))
from geometry_v11.v21 import three_stop as st
from geometry_v11.panels import Rejected


def snapshot(precision, size=(250., 140., 120.)):
    reading = st.leverage.Observation(np.array(size), np.diag(precision))
    return st.Snapshot(reading,reading)


class Three(unittest.TestCase):
    def setUp(self):
        self.v = dict(h=snapshot([1.,2.,3.]), a=snapshot([8.,2.,3.]),
                      b=snapshot([1.,9.,3.]), c=snapshot([1.,2.,6.]))
        self.g = {k:set(self.v)-{k} for k in self.v}

    def test_uncorrelated_spans(self):
        self.assertAlmostEqual(st.exposure_risk(np.diag([1.,2.,4.])), 1.75)
        scale = np.eye(3)+np.ones((3,3))
        self.assertAlmostEqual(st.exposure_risk(np.linalg.inv(scale)), 12.)

    def test_information_reduces_weakest(self):
        linked, chosen = st.candidates('h',self.g,self.v)
        self.assertEqual(len(linked),4)
        self.assertEqual(chosen['bottleneck'], ('a','b'))
        self.assertEqual(chosen['crosscheck'], ('a','b'))
        self.assertEqual(chosen['determinant'], ('a','b'))

    def test_third_pair_link_is_mandatory(self):
        self.g['a'].discard('b')
        self.g['c'].discard('h')
        with self.assertRaisesRegex(Rejected,'missing_direct_triangle'):
            st.candidates('h',self.g,self.v)

    def test_candidate_ignores_unlinked_sample(self):
        before = st.candidates('h',self.g,self.v)
        self.v['u'] = snapshot([1.e12]*3)
        self.g['u'] = {'a','b','c'}
        self.assertEqual(before,st.candidates('h',self.g,self.v))

    def test_untrusted_inputs(self):
        for precision in ([0.,2.,3.], [np.nan,1.,2.], [-1.,-2.,3.]):
            with self.assertRaisesRegex(Rejected,'invalid_uncertainty'):
                snapshot(precision).checked()
        with self.assertRaisesRegex(Rejected,'ambiguous_axis'):
            snapshot([1.,1.,1.], (140.,140.,120.)).checked()
        with self.assertRaisesRegex(Rejected,'duplicate_witness'):
            st.paired(self.v['h'],self.v['b'],self.v['b'],{},{})

    def test_inconsistent_triplet(self):
        self.v['h'] = snapshot([1.,1.,1.], (340.,140.,120.))
        with self.assertRaisesRegex(Rejected,'inconsistent_triplets'):
            st.candidates('h',self.g,self.v)


if __name__ == '__main__':
    unittest.main()
