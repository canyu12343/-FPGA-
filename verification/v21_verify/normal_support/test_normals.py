"""Pure projector tests, no E97 archive or imported grader."""
from pathlib import Path
import sys
import unittest
from dataclasses import replace

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'software/host_pc'))
import numpy as np
from geometry_v11.v21 import normal_support as algo
from geometry_v11.v21.contour.pencils import Traces


class Normal(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(7)
        self.uv = rng.normal(0.,40.,(2,8,2))
        self.j = rng.normal(0.,2.,(2,8,2,9))
        edges = np.array([[0,1],[2,0],[3,7],[0,4]])
        self.rows = Traces(np.tile(edges,(2,1)),np.repeat([0,1],4),rng.normal(0.,24.,(8,2)),
                           np.ones(8),np.ones(8,bool))

    def test_including_rotation_of_line(self):
        d = 1.e-5
        op = self.rows.distance
        truth = np.stack([(op(self.uv+j*d)-op(self.uv-j*d))/(2.*d)
                          for j in np.moveaxis(self.j,-1,0)],axis=1)
        np.testing.assert_allclose(algo.normal_rows(self.uv,self.j,self.rows),
                                   truth,atol=1.e-7,rtol=1.e-7)

    def test_tangent_cannot_constrain_size(self):
        flat = self.uv.copy()
        flat[:,:,1] = 0.
        move = self.j.copy()
        move[:,:,1] = 0.
        jac = algo.line_votes(flat,move,self.rows)
        np.testing.assert_allclose(jac,0.)

    def test_two_eyes_one_bad_penalizes_both(self):
        a,b = self.rows.pair.T
        target = .5*(self.uv[self.rows.eye,a]+self.uv[self.rows.eye,b])
        exact = replace(self.rows,target=target)
        truth = algo.line_votes(self.uv,self.j,exact)
        bad = target.copy()
        bad[0] += [45.,60.]
        other = algo.line_votes(self.uv,self.j,replace(exact,target=bad))
        self.assertLess(np.linalg.norm(other[4]),np.linalg.norm(truth[4]))
        np.testing.assert_allclose(other[[1,2,3,5,6,7]],truth[[1,2,3,5,6,7]])

    def test_repetition_carries_no_extra_weight(self):
        a,b = self.rows.pair.T
        target = .5*(self.uv[self.rows.eye,a]+self.uv[self.rows.eye,b])
        exact = replace(self.rows,target=target)
        m = algo.line_votes(self.uv,self.j,exact)
        copies = Traces(*(np.repeat(v,7,axis=0) for v in
                          (exact.pair,exact.eye,exact.target,exact.weight,exact.outer)))
        n = algo.line_votes(self.uv,self.j,copies)
        np.testing.assert_allclose(m.T@m,n.T@n,atol=1.e-10)

    def test_missing_eye_or_degenerate_line(self):
        with self.assertRaisesRegex(ValueError,'unpaired_edges'):
            algo.line_votes(self.uv,self.j,replace(self.rows,eye=np.zeros(8,int)))
        with self.assertRaisesRegex(ValueError,'degenerate_line'):
            algo.line_votes(self.uv*0.,self.j,self.rows)


if __name__=='__main__':
    unittest.main()
