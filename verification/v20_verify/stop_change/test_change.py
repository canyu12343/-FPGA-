"""Only generated optical motion and Q6 fields. No labels or hardware."""
import sys
from pathlib import Path
from unittest import TestCase, main
from unittest.mock import patch

import cv2
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[2]/'software/host_pc'))
from geometry_v11.v20.auto_pose import Body, Difference, Decision, WAIT
from geometry_v11.v20.stop_change import changed_slopes, Evidence, Selector

cv2.setNumThreads(1)
# Flow on the new stop is computed by the real LK implementation.
def surface(vals=(0,0,0,0), *, reverse=False, lower=False, sparse=False, seed=72):
    q=np.full((90,160),35*64,'u2')
    occ=np.zeros_like(q,bool)
    occ[25:65,50:90]=True
    for i,v in enumerate(vals):
        x=slice(50+i*10,60+i*10)
        q[25:45,x]=35*64-v
        q[45:65,x]=35*64-(0 if lower else (-v if reverse else v))
    if sparse:
        occ[:,51::2]=False
        occ[:,52::2]=False
    rng=np.random.default_rng(seed)
    return Body((50,25,40,40),occ,q,rng.integers(0,16,(360,640),dtype='u1')*17)


A=Difference(.75,400,.3,11.,19)
B=Difference(.55,400,.4,999.,0)
C=Difference(.75,400,.32,.02,22)


class Change(TestCase):
    def setUp(self):
        self.ref=surface()
        self.current=surface((-44,-20,2,27))
        self.e=Evidence()

    def arm(self):
        for _ in range(3):
            self.e.moved(A)

    def test_translation_and_exposure_offset(self):
        for values in ((0,)*4,(50,)*4,(-60,)*4,(-33,-31,-36,-39)):
            self.assertFalse(changed_slopes(self.ref,surface(values)))

    def test_two_heights_and_widths(self):
        self.assertTrue(changed_slopes(self.ref,self.current))
        for args in (dict(lower=True),dict(reverse=True),dict(sparse=True)):
            self.assertFalse(changed_slopes(self.ref,surface((-44,-20,2,27),**args)))

    def test_cannot_issue_on_occluded_or_lost_flow_alone(self):
        for d in (B,C, Difference(.22,100,.3,17.,9), Difference(.8,73,.38,12.,12)):
            for _ in range(WAIT*2):
                self.e.moved(d)
                self.assertIsNone(self.e.confirm(self.ref,self.current,d,True))
            self.assertEqual(self.e.remaining,0)

    def test_hysteresis_and_busy(self):
        self.arm()
        for i in range(WAIT+1):
            self.e.moved(B)
            self.assertEqual(self.e.confirm(self.ref,self.current,B,i>=WAIT),
                             'candidate' if i==0 else 'settling' if i<WAIT-1 else
                             'busy' if i==WAIT-1 else 'request')

    def test_sliding_clock_cannot_rearm_stale_evidence(self):
        self.arm()
        for _ in range(5*WAIT):
            self.e.moved(B)
        self.assertIsNone(self.e.confirm(self.ref,self.current,B,True))

    def test_invalid_change_resets_entire_wait(self):
        self.arm()
        for _ in range(WAIT-1):
            self.e.confirm(self.ref,self.current,B,True)
        self.assertIsNone(self.e.confirm(self.ref,self.ref,B,True))
        self.assertEqual(self.e.confirm(self.ref,self.current,B,True),'candidate')
        opp=surface((61,0,0,-40))
        self.assertEqual(self.e.confirm(self.ref,opp,B,True),'candidate')
        self.assertEqual(self.e.observations,1)

    def test_narrow_face_turn_and_single_stripe(self):
        def changed(vals,**kw):
            return changed_slopes(self.ref,surface(vals,**kw))
        self.assertTrue(changed((20,-38,0,0)))
        self.assertTrue(changed((0,0,20,-38)))
        self.assertTrue(changed((-21,55,0,0)))
        self.assertFalse(changed((0,-70,0,0)))
        self.assertFalse(changed((20,-38,0,0),reverse=True))
        self.assertFalse(changed((17,-17,0,0)))
        self.assertFalse(changed((12,-40,0,0)))

    def test_lack_of_new_texture_is_not_a_stop(self):
        self.arm()
        self.current.preview[:]=34
        for _ in range(WAIT+1):
            self.assertEqual(self.e.confirm(self.ref,self.current,B,True),'candidate')

    def test_identity_failure_cuts_change_state(self):
        s=Selector.__new__(Selector)
        s.turn=self.e
        s.recent=[]
        s.failure=None
        self.arm()
        s.cut("frame_gap")
        self.assertIsNone(s.locked)
        self.assertFalse(s.turn.remaining)
        self.assertEqual(s.failure,'frame_gap')

    def test_held_and_empty_evict_transient(self):
        for outcome in ('no_target','held','request','busy','search_support'):
            s=Selector.__new__(Selector)
            s.turn=self.e
            s.locked=self.ref
            self.arm()
            d=Decision(101,outcome)
            with patch('geometry_v11.v20.auto_pose.Selector._select',return_value=d):
                self.assertIs(s._select(101,None,None,None,9,True),d)
            self.assertFalse(s.turn.remaining)


if __name__=='__main__':
    main()
