"""Controls for assignment, no model generated from forecast or label."""
from begin import room,start
import unittest
from dataclasses import replace
if __name__=='__main__':
    start()

from route import p,VGA,HD,fixture,step,sample,pair,check_landings,np
import independent as probe


class Active(unittest.TestCase):
    def setUp(self):
        room()

    def test_absolute_median(self):
        rng=np.random.default_rng(4882)
        scale=[.006,.021,.005]
        draws=rng.normal(size=(16000,3))*scale
        seen=np.percentile(np.abs(np.median(draws,axis=1)),90)
        self.assertLess(abs(seen/p.median90(scale)-1),.04)
        self.assertLess(p.median90((2,1,1)),p.median90((2,2,1)))

    def test_independent_fit(self):
        for cam in (VGA,HD):
            for sign in (-1,1):
                obj=fixture(cam,44*sign,depth=1990,x=-140,tilt=16.,roll=7.)
                xyz=np.array(obj['corners'])
                for ids in ([0,1,2,3,5,7],[0,1,4,5,6,7],[0,1,2,3,4,5,7]):
                    uv=probe.project(xyz[None,ids,:],cam)
                    np.testing.assert_allclose(probe.fit(uv,ids,cam),[obj['dims']],rtol=1.e-8)

    def test_pose_marginalization(self):
        for cam in (VGA,HD):
            xyz=np.array(fixture(cam,37.,depth=1400.,roll=5.,tilt=17.)['corners'])
            v=p.Pose.read(xyz,cam)
            ids=sorted({i for a,b,_ in p.lines.visible(xyz,cam) for i in (a,b)})
            actual=p.uncertainty(v)
            # Independently differentiate absolute translation, rigid rotations
            # and log L/W/H by symmetric perturbation in 3-space.
            def image(d):
                rot=np.eye(3)+np.cross(d[3:6],np.eye(3))
                sides=v.side*np.exp(d[[8,6,7]])
                pts=v.center+d[:3]+(probe.feature(ids)*sides)@v.axes@rot
                return probe.project(pts[None],cam).ravel()
            J=np.stack([(image(a)-image(-a))/2.e-5 for a in np.eye(9)*1.e-5],1)
            expected=np.sqrt(np.diag(np.linalg.inv(J.T@J))[-3:])
            np.testing.assert_allclose(actual,expected,rtol=1.e-5)
            order=np.array([0,1,4,5,2,3,6,7])
            np.testing.assert_allclose(actual,p.uncertainty(p.Pose.read(xyz[order],cam)),rtol=1.e-7)

    def test_no_implicit_priority(self):
        obj=fixture(VGA,28.,depth=1100.)
        pack=pair(VGA,np.array(obj['corners']),False)
        self.assertIsNotNone(pack)
        state,receipt,cam,prior,strict=pack
        for malformed in ('L10','L/5',None,'',1,['L'],'WHL',True):
            for args in (pack,(state,{**receipt,'next':'wrong'},cam,prior,strict)):
                new,t=p.refocus(*args[:-1],malformed,printed=strict)
                self.assertIs(new,state)
                self.assertIs(t,args[1])
        self.assertIs(p.refocus(state,{**receipt,'next':'wrong'},cam,prior,'W',printed=False)[0],state)
        self.assertIs(p.refocus(state,receipt,cam,None,'W',printed=False)[0],state)
        self.assertIs(p.refocus(state,receipt,cam,replace(prior,final_px=9999),'H',printed=False)[0],state)
        once=replace(state,visits=state.visits[:1])
        self.assertIs(p.refocus(once,receipt,cam,prior,'W',printed=False)[0],once)

    def test_legal_routes(self):
        seen=0
        for cam,z in ((VGA,1100.),(HD,2200.)):
            for strict in (False,True):
                for angle in (-30.,27.,64.):
                    a=np.array(fixture(cam,angle,depth=z)['corners'])
                    pair_=pair(cam,a,strict)
                    if not pair_:
                        continue
                    seen+=1
                    old,receipt,_,prior,_=pair_
                    for code in p.CODES:
                        state,msg=p.refocus(*pair_[:-1],code,printed=strict)
                        self.assertEqual(msg['next_view'],state.target.receipt())
                        self.assertEqual(state.target.tolerance,old.target.tolerance)
                        self.assertEqual(receipt['next_view'],old.target.receipt())
                        self.assertIs(old.visits,state.visits)
                        self.assertEqual(old.token,state.token)
                        if state is not old:
                            self.assertNotEqual(state.target.turn,old.target.turn)
                            self.assertEqual(code,msg['view_priority']['axes'])
                            self.assertFalse(msg['view_priority']['metric_authorized'])
                            self.assertGreaterEqual(state.target.face_px,prior.final_px)
                            check_landings(state,cam,strict)
        self.assertGreaterEqual(seen,2)


if __name__=='__main__':
    test=unittest.main(exit=False)
    print(room())
    raise SystemExit(int(not test.result.wasSuccessful()))
