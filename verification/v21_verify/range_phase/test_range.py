"""The residual sign and the binocular principal-point term matter."""
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'software/host_pc'))
from geometry_v11.v21 import range_phase as rp
from geometry_v11.panels import Rejected


class Range(unittest.TestCase):
    def setUp(self):
        self.cam = dict(cx=319.,cy=240.,fx=615.,fy=613.,baseline_mm=30.,d_cx=-1.2)
        n = np.array([0., -.96, -.28])
        u = np.array([1.,0.,0.])
        v = np.cross(n,u)
        axes = np.array([n,.8*u+.6*v,-.6*u+.8*v])
        self.pose = rp.Pose(np.array([20.,35.,995.]),axes,np.array([140.,244.,111.]))

    def test_exact_disparity_ratio_of_plane(self):
        p,cam = self.pose,self.cam
        axis = p.axes[2]
        mid = np.array([15.,0.,0.])
        idx = [0,1,3,2]
        off = p.xyz[0]@axis
        for mode in ('translate','dilate'):
            for step in (.005,-.005):
                updated = rp.apply(p,cam,step,mode)
                off_new = updated.xyz[0]@axis
                d = np.linspace(15.,19.,7)
                pairs = [SimpleNamespace(inlier=True,d_model_px=x+cam['d_cx'],
                                       delta_d_px=x*(off/off_new-1.)) for x in d]
                ob = SimpleNamespace(trusted=True,visible=True,delta_d_px=pairs[3].delta_d_px,
                                     patches=pairs,sigma_px=.027,n_inlier_patches=7,
                                     axis=2,corner_indices=idx)
                plane = rp.Plane.read(ob,p,cam)
                self.assertAlmostEqual(rp.correction([plane],mode),step,places=10)
                np.testing.assert_allclose(updated.center-mid,(p.center-mid)*(1.+step))
                if mode=='translate':
                    np.testing.assert_array_equal(updated.spans,p.spans)
                else:
                    np.testing.assert_allclose(updated.spans,(1.+step)*p.spans)

    def test_conflicting_faces(self):
        a = rp.Plane(.05,.02,18.,1.,1.)
        b = rp.Plane(-.1,.02,20.,1.,1.)
        self.assertLess(rp.correction([a],'dilate'),0.)
        for pair in ([a],[a,b],[]):
            with self.assertRaises(Rejected):
                rp.correction(pair,'concordant')

    def test_invalid(self):
        for coeff in (0.,1.e-4):
            with self.assertRaises(Rejected):
                rp.correction([rp.Plane(.05,.02,18.,1.,coeff)],'translate')
        with self.assertRaises(Rejected):
            rp.apply(self.pose,self.cam,.2,'dilate')

    def test_no_texture_no_correction(self):
        img = np.full((480,640),113,'u1')
        proposals, diag = rp.variants(self.pose,self.cam,(img,img))
        self.assertFalse(any(proposals.values()))
        self.assertEqual(diag['planes'],0)


if __name__ == '__main__':
    unittest.main()
