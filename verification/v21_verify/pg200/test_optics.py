"""Manufactured profiles, full camera projections, and fail-closed examples."""
import unittest
from unittest.mock import patch

from camera import np, package
from geometry_v11.v21 import gravity_profile as gp, contour, assess
from geometry_v11.v21.gravity_profile import prism
from geometry_v11.joint import lines
from geometry_v11.panels import Rejected


class Experiment(unittest.TestCase):
    def setUp(self):
        self.cam = dict(fx=610.,fy=621.,cx=313.,cy=244.,d_cx=.5,
                        baseline_mm=30.,width=640,height=480)
        self.normal = np.array([0.,-.96,-.28])
        self.rig = gp.Support.make(self.cam,self.normal,350.,.05)

    def profile(self):
        # Closed form from a known corner on the level plane, independent
        # lengths, support height and yaw. Use no renderer or real image.
        x0,z0,h = 13.,920.,175.
        c,t = .8,.6
        a,b = 264.,116.
        s = self.rig
        ends = np.array([(x0-b*t)/(z0+b*c),(x0+a*c)/(z0+a*t)])
        bearings = np.linspace(*ends,116)
        z_front = np.maximum((c*z0-t*x0)/(c-t*bearings),
                             (t*z0+c*x0)/(t+c*bearings))
        z_back = np.minimum((c*z0-t*x0+b)/(c-t*bearings),
                            (t*z0+c*x0+a)/(t+c*bearings))
        wall = s.fb/z_front
        top = (s.h-h)/z_back
        v = np.linspace(top, .96*s.h/z_front, 28)
        d = np.minimum(wall, s.fb*v/(s.h-h))
        u = np.broadcast_to(bearings,d.shape)
        return gp.Columns(s,u.ravel(),v.ravel(),d.ravel(),bearings,wall,top,ends)

    def test_prism_exact(self):
        result = gp.Prism.fit(self.profile())
        pose = result.inspect()
        np.testing.assert_allclose(pose.spans,[175.,264.,116.],atol=.001)
        np.testing.assert_allclose(pose.xyz[::2]@self.normal,-350.,atol=1.e-6)
        self.assertLess(result.score['q_p75'],.001)

    def test_level_rays(self):
        p = gp.Prism.fit(self.profile()).box.xyz
        uv = lines.projection(p,self.cam)[0]
        u,v,z = self.rig.rays(uv[:,0],uv[:,1])
        np.testing.assert_allclose(v/z,(-p@self.normal)/(p@self.rig.ahead))
        np.testing.assert_allclose(u/z,(p@self.rig.right)/(p@self.rig.ahead))
        # Each vertical segment collapses into a column in level coordinates.
        np.testing.assert_allclose((u/z)[::2], (u/z)[1::2],atol=1.e-10)

    def test_round_trip_with_different_focal_lengths(self):
        s = self.rig
        p = gp.Prism.fit(self.profile()).box
        rig = contour.Lean.make(self.cam,p,s.n,s.h,s.sigma)
        x = rig.vector(p)
        np.testing.assert_allclose(rig.model(x).xyz,p.xyz)
        self.assertLess(abs(rig.contact(x)),1.e-6)
        for delta in (-.8,0.,.6):
            z = x.copy()
            z[6] = delta
            expected = lines.projection(rig.model(z).xyz,self.cam)
            np.testing.assert_allclose(rig.projection(z),expected,atol=1.e-9)

    def test_multiple_components(self):
        from geometry_v11.v21.gravity_profile.columns import patches
        a = np.zeros((480,640),bool)
        a[80:240,90:195] = True
        a[100:264,320:425] = True
        with self.assertRaisesRegex(Rejected,'multiple_foregrounds'):
            patches(a,~a)

    def test_empty_contour(self):
        pose = gp.Prism.fit(self.profile()).box
        dark = np.zeros((480,640),'u1')
        with self.assertRaisesRegex(Rejected,'unresolved_edges'):
            contour.pencils.observe((dark,dark),pose.xyz,self.cam,4.)

    def test_reject_no_q6(self):
        q = np.full((480,640),65535,'u2')
        with self.assertRaisesRegex(Rejected,'no_supported_component'):
            gp.propose(self.cam,self.normal,350.,.05,q,np.ones_like(q,bool))

    def test_bad_burst_never_authorizes(self):
        gray = np.ones((480,640),'u1')
        f = package((gray,gray),np.full_like(gray,1000,dtype='u2'),gray)
        for frames,cam in (([f]*8,self.cam),([f]*7,self.cam),
                           ([f.copy()]*8,self.cam),([f]*8,{})):
            a,b,r = assess.evaluate(frames,cam)
            self.assertIsNone(a)
            self.assertIsNone(b)
            self.assertFalse(r['metric_authorized'])
            self.assertFalse(r['accuracy_verified'])

    def test_model_dropped_on_veto(self):
        marker = {'method':'walls'}
        with patch.object(assess,'evidence',return_value=(None,None,None)), \
                patch.object(assess,'nominate',return_value=marker), \
                patch.object(assess,'confirm',side_effect=Rejected('missing_wall_range')):
            a,b,report = assess.evaluate(None,self.cam)
            self.assertIs(a,marker)
            self.assertIsNone(b)
            self.assertEqual(report['reason'],'missing_wall_range')


if __name__ == '__main__':
    unittest.main()
