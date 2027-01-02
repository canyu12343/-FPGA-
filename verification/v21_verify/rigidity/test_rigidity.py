"""Numerical, fixed-exposure and refusal contracts for the coupled solver."""
import sys
import unittest
from pathlib import Path
import numpy as np
import cv2

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT/'software/host_pc'), str(ROOT/'verification/v21_verify/pg200')]
from geometry_v11.v21 import rigidity as rig
from geometry_v11.panels import Rejected


def summary(length, rel, panel, slope):
    o = rig.leverage.Observation
    return rig.three_stop.Snapshot(o(np.array(length)*np.exp(rel),np.diag(panel)),
                                  o(np.array(length)*np.exp(rel),np.diag(slope)))


class TestVolume(unittest.TestCase):
    def test_one_equation(self):
        x = np.log([250.,100.,140.])
        p = np.diag([4.,1.,2.])
        out = rig.restore_volume(x,p,x.sum()+.007)
        np.testing.assert_allclose(out-x,[.001,.004,.002],atol=1.e-12)
        np.testing.assert_allclose(rig.restore_volume(x,p,x.sum()),x)
        self.assertAlmostEqual(out.sum()-x.sum(),.007)

    def test_minimum_correlated(self):
        p = np.diag([3.,5.,4.]) + np.ones((3,3))
        x = np.array([1.,3.,5.])
        z = rig.restore_volume(x,p,x.sum()-.05)
        cost = (z-x)@p@(z-x)
        for offset in ([1.,0.,-1.],[-1.,-1.,2.]):
            error = z-x+.001*np.array(offset)
            self.assertGreater(error@p@error,cost)
        for bad in (np.diag([1.,0.,1.]),np.eye(4),np.full((3,3),np.nan)):
            with self.assertRaises(Rejected):
                rig.restore_volume(x,bad,10.)

    def test_common_volume(self):
        size = [260.,100.,135.]
        a = summary(size,[.02,.008,-.002],[9.,1.,2.],[1.,10.,2.])
        b = summary(size,[-.01,-.03,.01],[1.,11.,1.],[8.,2.,1.])
        c = summary(size,[.0,.0,.0],[2.,2.,1.],[2.,1.,3.])
        panel, product = rig.aggregate([a,b,c])
        _, swapped = rig.aggregate([b,a,c])
        np.testing.assert_allclose(swapped,product)
        pure = rig.leverage.solve([c.slope,b.slope,a.slope],'novelty')
        self.assertAlmostEqual(np.log(product).sum(),np.log(pure).sum())
        self.assertFalse(np.allclose(product,panel))
        for bad in ([c],[c,b,c],[a,c,a,b]):
            with self.assertRaises(Rejected):
                rig.aggregate(bad)

    def test_conditional_derivative(self):
        # First-order KKT equation for the observed cells, checked by
        # finite differences using independently transformed vertices.
        from camera import optics, cases, B_SHORT
        obs,truth = optics(cases()[0],640,B_SHORT)
        cam, q = obs['cam'],obs['q']
        old = rig.measure.geometry(truth['dims'],truth['corners'],cam)
        s = rig.Sensitivity.read(old,cam,q,obs['valid'])
        initial = rig.Pose.from_vertices(old['corners'])
        x = np.array(old['dims'])
        np.testing.assert_allclose(s.move(x).xyz,initial.xyz,atol=1.e-9)
        step = 1.e-5
        d = np.array([.24,-.14,.4])
        out = s.move(x*np.exp(d*step))
        j = rig.leverage.physical_jacobian(s.pose,s.order)
        motion = s.conditional@d
        theory = j@np.r_[motion,d]
        base = rig.lines.projection(initial.xyz,cam)
        observed = (rig.lines.projection(out.xyz,cam)-base)/step
        np.testing.assert_allclose(observed,theory,rtol=2.e-4,atol=.002)
        self.assertLess(rig.compatibility(old,out,cam),.01)
        with self.assertRaises(Rejected):
            s.move(x*1.3)
        with self.assertRaises(Rejected):
            rig.compatibility(old,rig.Pose(initial.center+[80.,0.,0.],initial.axes,initial.spans),cam)


if __name__=='__main__':
    cv2.setNumThreads(1)
    unittest.main()
