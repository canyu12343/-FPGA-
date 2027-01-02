"""Synthetic geometry and one-use guards. No archive or board dependencies."""
from dataclasses import replace
from unittest import TestCase,main
from unittest.mock import patch
import pickle

import paired_trial as bench
from camera import burst,cases,np
from geometry_v11.v21 import paired_outline as pair


class Two(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case = cases()[0]
        cls.a,cls.cam,gt = burst(cls.case,640,'ideal')
        first = pair.Capture.read(cls.a,cls.cam)
        cls.command = pair.guided.target(first.proposal,cls.cam,[])
        cls.moved = cls.case.rotate(cls.command['delta_deg'])
        cls.b,_,_ = burst(cls.moved,640,'ideal')
        cls.first = first
        cls.second = pair.Capture.read(cls.b,cls.cam)
        cls.v0 = first.readout(cls.cam)
        cls.v1 = cls.second.readout(cls.cam)

    def start(self):
        self.seq = pair.Sequence()
        self.addCleanup(self.seq.close)
        return self.seq.advance(self.a,self.cam)

    def test_metric_and_swap(self):
        (a,b),info = pair.fit(self.v0,self.v1)
        self.assertLessEqual(info['loss'],info['initial'])
        np.testing.assert_allclose(a.spans[self.v0.order],b.spans[self.v1.order],atol=1e-6)
        self.assertLess(float(np.max(abs(np.array(b.model(self.cam)['dims']) /
                                         self.case.dims - 1.))),.025)
        (other,back),_ = pair.fit(self.v1,self.v0)
        np.testing.assert_allclose(a.xyz,back.xyz,atol=.001)
        np.testing.assert_allclose(b.xyz,other.xyz,atol=.001)
        alt = np.arange(8)
        ix = ((alt&1)|((alt&2)<<1)|((alt&4)>>1))
        reorder = dict(corners=self.second.model['corners'])
        reorder['corners'] = np.asarray(reorder['corners'])[ix]
        view = pair.View.read(reorder,self.cam,self.second.chart,
                              self.second.meta['sigma_px'],self.second.ev)
        (aa,bb),_ = pair.fit(self.v0,view)
        np.testing.assert_allclose(aa.xyz,a.xyz,atol=.01)
        np.testing.assert_allclose(bb.xyz[ix],b.xyz,atol=.01)

    def test_no_old_output_after_loss(self):
        self.assertIsNotNone(self.start()['local'])
        final = self.seq.advance((),self.cam,continuous=True)
        self.assertTrue(all(final[k] is None for k in bench.ARMS[1:]))
        self.assertIsNone(self.seq._old)
        with self.assertRaisesRegex(RuntimeError,'end_of_series'):
            self.seq.advance(self.b,self.cam,continuous=True)

    def test_fresh_continuous_and_copy(self):
        first = self.start()
        first['local']['dims'][0] = 0.
        first['command']['delta_deg'] = -999
        r = self.seq.advance(self.b,self.cam,continuous=True)
        self.assertEqual(r['trace']['joint'],'used')
        self.assertFalse(r['trace']['metric_authorized'])
        self.assertFalse(r['trace']['identity_verified'])
        self.assertIsNotNone(r['joint'])
        self.assertIsNone(self.seq._old)

    def test_never_transfer_without_identity(self):
        self.start()
        out = self.seq.advance(self.b,self.cam)
        self.assertIsNotNone(out['local'])
        self.assertEqual(out['local'],out['joint'])
        self.assertEqual(out['trace']['joint'],'no_continuity')

    def test_old_veto_cannot_create_success(self):
        self.start()
        with patch.object(pair.Capture,'veto',side_effect=ValueError('old_invalid')):
            r = self.seq.advance(self.b,self.cam,continuous=True)
        self.assertEqual(r['trace']['joint'],'old_invalid')
        self.assertEqual(r['joint'],r['local'])
        self.assertIsNotNone(r['local'])

    def test_reused_or_changed(self):
        self.start()
        out = self.seq.advance(self.a,self.cam,continuous=True)
        self.assertEqual(out['trace']['reason'],'reused_exposure')
        self.assertIsNone(out['joint'])
        self.start()
        out = self.seq.advance(self.b,dict(self.cam,fx=self.cam['fx']+.1),continuous=True)
        self.assertEqual(out['trace']['reason'],'camera_changed')
        self.assertIsNone(out['local'])

    def test_q6_tamper_and_serialization(self):
        first = replace(self.first,source=tuple())
        with self.assertRaisesRegex(ValueError,'changed_input'):
            first.intact()
        for obj in (pair.Sequence(),first,self.v0):
            with self.assertRaisesRegex(TypeError,'local_observations_only'):
                pickle.dumps(obj)

    def test_unmeasured_rejected(self):
        self.start()
        bad = replace(self.second,model=None,reason='new_failed')
        with patch.object(pair.Capture,'read',return_value=bad):
            out = self.seq.advance(self.b,self.cam,continuous=True)
        self.assertTrue(all(out[k] is None for k in bench.ARMS[1:]))
        self.assertEqual(out['trace']['joint'],'unverified_station')

    def test_pivot_requires_fixed_center(self):
        motion = bench.shift(self.moved,25.)
        self.assertGreater(motion.distance,self.moved.distance)
        frames,cam,_ = burst(motion,640,'ideal')
        third = pair.Capture.read(frames,cam)
        v2 = third.readout(cam)
        with self.assertRaisesRegex(ValueError,'pivot_moved'):
            pair.fit(self.v0,v2,pivot=True)
        (a,b),_ = pair.fit(self.v0,v2)
        self.assertAlmostEqual(b.center[0]-a.center[0],25.,delta=2.)


if __name__=='__main__':
    main()
