"""Test delayed completion, one-eye faults and no stale display on synthetic Q6."""
from threading import Event
from unittest import TestCase,main
from unittest.mock import patch

import desk_trial as lab
from camera import np, cases, DTYPE
from geometry_v11.v21 import turn_desk as api


def edit(a,k,value):
    new = a.copy()
    new[k] = value
    new.setflags(write=False)
    return new


class Station(TestCase):
    @classmethod
    def setUpClass(cls):
        # One real computational geometry proposal from generated stereo.
        seq = list(lab.shots(cases()[0],640,'ideal',0,10))
        frames = tuple(p[0] for p in seq)
        cls.cam = seq[0][1]
        cls.ref = api.search.profile(frames[:8],cls.cam)
        assert cls.ref.local is not None
        cls.frame = frames[0]

    def frame_at(self,k):
        # Stable images with distinct edge bytes per exposure. These bytes
        # solely exercise reuse checks. No derived accuracy is reported.
        f = self.frame.copy()
        f['raw_right'][0,:4] = np.frombuffer(int(k+800).to_bytes(4,'little'),'u1')
        f['raw_left'][0,:4] = np.frombuffer(int(k+400).to_bytes(4,'little'),'u1')
        f.setflags(write=False)
        return f

    def start(self,engine=None):
        if engine is None:
            engine = lambda frames,cam:self.ref
        self.ui = self.enterContext(api.Desk(self.cam,estimator=engine))
        self.ctr = 0

    def item(self,f=None,cam=None,stamp=19):
        self.ctr += 1
        return self.ui.push(self.ctr,self.frame_at(self.ctr) if f is None else f,
                            self.cam if cam is None else cam,epoch=stamp)

    def batch(self):
        for i in range(8):
            x = self.item()
            self.assertIsNone(x['current'])
        self.assertEqual(x['state'],'solving')
        self.ui.drain_for_test()

    def complete(self):
        self.batch()
        vote = self.item()
        self.assertEqual(vote['votes'],1)
        self.assertIsNone(vote['current'])
        self.assertIsNone(vote['action'])
        return self.item()

    def test_only_after_two_new_checks(self):
        self.start()
        self.assertTrue(self.complete()['current'])
        y = self.item()
        self.assertEqual(y['current']['source'],8)
        self.assertEqual(y['current']['frame'],11)
        self.assertEqual((y['count'],len(self.ui.records())),(1,1))
        self.assertFalse(y['metric_authorized'])
        self.assertFalse(y['accuracy_verified'])

    def test_no_history_substitution_on_gap(self):
        self.start()
        self.complete()
        self.ctr += 3
        fresh = self.item()
        self.assertEqual(fresh['fresh'],1)
        self.assertIsNone(fresh['current'])
        self.assertNotIn('dims',str(fresh))
        self.assertEqual(self.ui.records()[0].checked,10)
        self.assertFalse(self.ui.lost()['current'])
        self.assertEqual(self.complete()['current']['source'],22)
        self.assertEqual(len(self.ui.records()),2)

    def test_discard_delayed_and_retain_latest_window(self):
        start,unlock = Event(),Event()
        used = []
        def slow(frames,cam):
            used.append(int.from_bytes(frames[-1]['raw_left'][0,:4].tobytes(),'little')-400)
            start.set()
            if not unlock.wait(10.):
                raise RuntimeError('test_buffer')
            return self.ref
        self.start(slow)
        self.addCleanup(unlock.set)
        for i in range(8):
            self.item()
        self.assertTrue(start.wait(4.))
        self.ctr += 2
        for i in range(10):
            r = self.item()
            self.assertIsNone(r['current'])
        self.assertEqual(self.ui.attempts,1)
        unlock.set()
        self.ui.drain_for_test()
        result = self.item()
        self.assertEqual(result['state'],'solving')
        self.assertEqual(self.ui.discarded,1)
        self.ui.drain_for_test()
        self.assertEqual(used,[8,21])
        self.assertIsNone(self.item()['current'])
        self.assertEqual(self.item()['current']['source'],21)
        self.assertEqual(len(self.ui.records()),1)

    def test_duplicate_and_one_eye(self):
        self.start()
        self.complete()
        again = edit(self.frame_at(11),'raw_right',self.frame_at(1)['raw_right'])
        x = self.item(again)
        self.assertEqual(x['reason'],'repeated_eye')
        self.assertIsNone(x['current'])
        same = self.frame_at(12)
        self.assertEqual(self.item(edit(same,'raw_left',same['raw_right']))['reason'],'copied_eye')
        self.assertEqual(self.item(edit(self.frame_at(13),'raw_right',0))['reason'],'poor_signal')
        self.ctr -= 1
        self.assertEqual(self.item()['reason'],'duplicate_or_late')

    def test_removed_depth_hides_model_immediately(self):
        self.start()
        self.complete()
        bad = edit(self.frame_at(11),'conf',0)
        r = self.item(bad)
        self.assertEqual(r['state'],'withdrawn')
        self.assertIsNone(r['current'])
        self.assertEqual(r['stored'],1)
        self.assertIsNone(self.item()['current'])

    def test_changed_center_or_eye(self):
        self.start()
        self.complete()
        f = self.frame_at(11).copy()
        f['raw_right'][234:246,314:326] = 255
        f.setflags(write=False)
        y = self.item(f)
        self.assertEqual(y['state'],'moving')
        self.assertIsNone(y['current'])
        self.assertEqual(self.item(stamp=20)['reason'],'new_session_required')
        self.assertEqual(self.item(cam=dict(self.cam,cx=self.cam['cx']+.1))['reason'],
                         'calibration_changed')

    def test_changed_pose_needs_three_fresh_votes(self):
        # No turn instruction here. Isolate the stricter motion path from
        # the separate commanded-turn test of the actual geometry.
        self.enterContext(patch.object(api.search.guided,'target',
                                      return_value={'action':'stop'}))
        self.start()
        self.assertTrue(self.complete()['current'])
        f = self.frame_at(11).copy()
        f['raw_left'][234:246,314:326] = 255
        f.setflags(write=False)
        self.assertEqual(self.item(f)['state'],'moving')
        self.batch()
        for i in (1,2):
            vote = self.item()
            self.assertIsNone(vote['current'])
            self.assertEqual((vote['votes'],vote['required']),(i,3))
        now = self.item()
        self.assertEqual((now['current']['source'],now['current']['frame']),(19,22))
        self.assertEqual((now['votes'],now['required']),(3,3))

    def test_partial_has_no_number(self):
        self.start(lambda *a:api.search.Proposal(self.ref.seed,None,'missing_wall'))
        self.batch()
        x = self.item()
        self.assertEqual(x['state'],'turn_needed')
        self.assertTrue(x['action'])
        self.assertIsNone(x['current'])
        self.assertEqual(x['count'],0)
        self.assertIsNone(self.ui.lost()['action'])

    def test_invalid_input_and_close(self):
        self.start()
        self.assertEqual(self.item(np.zeros((480,640),DTYPE))['reason'],'invalid_source')
        self.ui.close()
        with self.assertRaisesRegex(RuntimeError,'closed'):
            self.item()

    def test_contact_rays_equal_full_frame(self):
        from udp_contest_v9 import reliable
        model = dict(self.ref.local,method=self.ref.seed['method'])
        sparse = api.search.Measured(self.cam,model)
        seed = self.frame
        rng = np.random.default_rng(935)
        for k in range(12):
            f = seed.copy()
            if k%4==0:
                f['conf'] = 0
            elif k%4==1:
                f['conf'] = rng.integers(0,256,f.shape,dtype=np.uint8)
            elif k%4==2:
                f['disp_q'] = rng.integers(0,65536,f.shape,dtype=np.uint16)
            q,c = f['disp_q'],f['conf']
            self.assertEqual(sparse(q,c),sparse.probe(q,reliable(q,c)))

    def test_packed_snapshot_and_fingerprint(self):
        from hashlib import sha256
        for h,w in ((480,640),(720,1280)):
            raw = np.random.default_rng(w).integers(0,256,(h,w*DTYPE.itemsize),
                                                    dtype=np.uint8).view(DTYPE)
            raw.flags.writeable = False
            eyes = api._accept(raw,dict(width=w,height=h))
            self.assertEqual(eyes,tuple(sha256(raw[k].tobytes()).digest()
                                        for k in ('raw_left','raw_right')))
            frozen = api._copy(raw)
            self.assertEqual(frozen.shape,raw.shape)
            self.assertFalse(frozen.flags.writeable or np.shares_memory(frozen,raw))
            np.testing.assert_array_equal(frozen.view('u1'),raw.view('u1'))


if __name__=='__main__':
    main()
