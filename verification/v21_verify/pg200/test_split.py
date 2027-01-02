"""Invariant checks for the advisory parallel proposer."""
from threading import Event
from unittest import TestCase, main
from unittest.mock import patch

import split_trial as trial
from camera import B_SHORT, cases, burst, np
from geometry_v11.v21 import split_search as sp


class Compare(TestCase):
    @classmethod
    def setUpClass(cls):
        trial.trial.start()
        cls.frames,cls.cam,_ = burst(cases()[0],640,'ideal',B_SHORT)

    def test_geometric_inputs(self):
        f = self.frames
        with sp.Session() as engine:
            for w in (640,1280):
                f,cam,_ = burst(cases()[0],w,'ideal',B_SHORT)
                chart0,i0,e0 = sp.assess.evidence(f,cam)
                chart1,i1,e1 = engine.evidence(f,cam)
                self.assertEqual(i0,i1)
                np.testing.assert_array_equal(chart0.n,chart1.n)
                for key in ('med','pool','pairs','eyes','observed'):
                    for u,v in zip(getattr(e0,key),getattr(e1,key),strict=True):
                        np.testing.assert_array_equal(u,v)
                del e0,e1,f

    def test_last_exposure_motion(self):
        f = list(self.frames)
        shot = f[4].copy()
        shot['raw_left'][201:241,105:147] = 0
        shot.flags.writeable = False
        f[4] = shot
        with self.assertRaisesRegex(ValueError,'moved_surface'):
            sp.validate(f,self.cam)

    def test_alias(self):
        with self.assertRaisesRegex(ValueError,'repeated_eye'):
            sp.validate(self.frames[:7]+self.frames[:1],self.cam)

    def test_resolve_both_halves_on_expected_veto(self):
        ran = [Event(),Event(),Event()]
        def fault(ev,slot,cam):
            ran[slot].set()
            if slot==1:
                raise ValueError('missing_half')
            return np.ones(3),{}
        with sp.Session() as engine, patch.object(engine,'_slot',side_effect=fault):
            with self.assertRaisesRegex(ValueError,'missing_half'):
                engine.evidence(self.frames,self.cam)
            self.assertTrue(all(x.is_set() for x in ran))

    def test_backend_error_not_hidden(self):
        def fault(ev,slot,cam):
            if slot==2:
                raise RuntimeError('backend')
            raise ValueError('geometry')
        with sp.Session() as engine, patch.object(engine,'_slot',side_effect=fault):
            with self.assertRaisesRegex(RuntimeError,'backend'):
                engine.evidence(self.frames,self.cam)

    def test_inconsistent_floor_disqualifies_full_answer(self):
        ref = np.ones(3)
        for w in (640,1280):
            with self.assertRaisesRegex(ValueError,'inconsistent_floor'):
                sp._chart(ref,{'sigma_px':.1},[ref,ref+[0.,0.,1.]],
                          dict(self.cam,width=w,height=480 if w==640 else 720),.1)

    def test_closed(self):
        with sp.Session() as engine:
            pass
        with self.assertRaisesRegex(RuntimeError,'closed'):
            engine.evidence(self.frames,self.cam)


if __name__=='__main__':
    main()
