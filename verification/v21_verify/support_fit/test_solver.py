"""Small, deterministic differential and rejection checks. No camera or E97 files."""
from pathlib import Path
import unittest
import sys
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'software/host_pc'))
from geometry_v11.v21.support_fit import Pose, Rig, ribbons, lines, Depth
from geometry_v11.panels import Rejected


def sample():
    cam = dict(cx=321.2, cy=239., fx=620., fy=625., d_cx=.3, baseline_mm=30.)
    # Independent axis construction, left-handed orientation allowed.
    n = np.array([0.,-.96,-.28])
    u = np.array([1.,0.,0.])
    v = np.cross(n,u)
    a, b = .8*u+.6*v, -.6*u+.8*v
    p = Pose(np.array([-45.,30.,900.]),np.array([n,a,b]),np.array([130.,210.,110.]))
    return Rig(p, cam, n, 340.), p


class Differentials(unittest.TestCase):
    def check(self, f):
        rig,p = sample()
        v,j = f(rig,p)
        step = 1.e-5
        cols=[]
        for x in np.eye(9)*step:
            plus,_ = f(rig,rig.move(p,x))
            minus,_ = f(rig,rig.move(p,-x))
            cols.append((plus-minus)/(2.*step))
        numeric=np.stack(cols,axis=-1)
        np.testing.assert_allclose(numeric,j,atol=2.e-6,rtol=2.e-5)

    def test_both_projections(self):
        self.check(lambda r,p:r.project(p,r.linear(p)[-1]))

    def test_contact(self):
        self.check(lambda r,p:r.priors(p,r.linear(p),True))

    def test_foreshortened_lines(self):
        data = ribbons.StrokeSet(np.array([0,1,7]),np.array([4,3,6]),
                  np.arange(12).reshape(2,3,2)*2.+250.,np.ones(3),np.zeros(3,bool))
        self.check(lambda r,p:data.linear(*r.project(p,r.linear(p)[-1])))

    def test_disparity(self):
        rays = np.array([[.01,.05,1.],[-.02,.08,1.],[.1,-.14,1.]])
        obs=Depth(rays,np.arange(3),np.array([.5,-.5,.5]),np.array([21.,20.,20.]),
                  np.ones(3),np.ones(3),np.ones(3,bool))
        self.check(lambda r,p:obs.linear(r,p,r.linear(p)))

    def test_geometry_order(self):
        r,p = sample()
        q=Pose.from_vertices(p.xyz)
        np.testing.assert_allclose(p.spans,q.spans)
        np.testing.assert_allclose(q.model(r.cam)['dims'],[210.,110.,130.])
        with self.assertRaises(Rejected):
            x = p.xyz.copy()
            x[7,0]+=1.
            Pose.from_vertices(x)

    def test_absent_native_support(self):
        r,_=sample()
        bad=np.zeros((480,640),'u2')
        with self.assertRaises(Rejected):
            Depth.observe(r,bad,bad>0)

    def test_no_fake_contour(self):
        r,_=sample()
        dark=np.zeros((480,640),'u1')
        with self.assertRaises(Rejected):
            ribbons.observe((dark,dark),r)


if __name__=='__main__':
    unittest.main()
