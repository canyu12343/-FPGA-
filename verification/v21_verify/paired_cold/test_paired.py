"""Synthetic only. Stress failures as well as the ordinary decision."""
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase, main, mock
import os
import sys

for k in ('OPENBLAS_NUM_THREADS','NUMEXPR_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):
    os.environ[k] = '1'
sys.path.insert(0, str(Path(__file__).resolve().parents[3]/'software/host_pc'))
from geometry_v11.v21 import paired_cold as p

reject = dict(reason='too_few', ms=2.5)
cam = dict(fx=620., fy=620., cx=320., cy=240., baseline_mm=30., d_cx=0.)


def cuboid(span=130.):
    return dict(dims=[span, 54., 70.], xyz=[0.,0.,500.],
                rig_range_mm=500., accuracy_verified=False, ms=5.)


def frames(frozen=False):
    out = []
    for i in range(8):
        f = p.np.zeros(p.channel.SHAPE, dtype=p.DTYPE)
        f['raw_left'][0,0] = i
        f['raw_right'][0,0] = i if not frozen else 0
        f.flags.writeable = False
        out.append(f)
    return out


class Window(TestCase):
    def test_independent(self):
        p.check_window(frames(), cam)
        with self.assertRaisesRegex(ValueError, 'repeated_eye'):
            p.check_window(frames(True), cam)

    def test_layout(self):
        fs = frames()
        fs[1].flags.writeable = True
        with self.assertRaisesRegex(ValueError, 'read_only_burst'):
            p.check_window(fs, cam)
        with self.assertRaisesRegex(ValueError, 'invalid_camera'):
            p.check_window(frames(), dict(cam, size=700))

    def test_motion_is_veto(self):
        f = frames()
        s = p.Session()
        s._worker = mock.Mock()
        motion = SimpleNamespace(backend='test',score=1.01)
        with mock.patch.object(p.cold_extra, 'motion', return_value=motion), \
                mock.patch.object(p.burst_fast, 'evidence') as evidence:
            with self.assertRaisesRegex(ValueError, 'moved_surface'):
                s.cold(f, cam)
            evidence.assert_not_called()

    def test_guard_and_inactive(self):
        s = p.Session()
        with self.assertRaisesRegex(RuntimeError, 'no_lid_worker'):
            s.cold((), cam)
        with s._owner():
            with self.assertRaisesRegex(RuntimeError, 'busy_session'):
                s.cold((), cam)

    def test_agreement_and_conflict(self):
        m = p.reduce_ordered(cuboid(),cuboid(131.),{})
        self.assertEqual(m['method'], 'top')
        self.assertTrue(m['unassisted_check'])
        self.assertEqual(p.reduce_ordered(reject,cuboid(),{})['method'], 'facets')
        with self.assertRaisesRegex(ValueError, 'competing_methods'):
            p.reduce_ordered(cuboid(),cuboid(160.),{})
        with self.assertRaisesRegex(ValueError, 'missing_views'):
            p.reduce_ordered(reject,reject,{})


class FakePipe:
    def __init__(self, fault):
        self.fault = fault

    def send(self, v):
        if v is not None:
            self.tag = v[0]

    def poll(self, timeout):
        return self.fault != 'timeout'

    def recv(self):
        i,c,b = self.tag
        status = self.fault if self.fault in ('refuse','retired') else 'ok'
        return ('lid', (i-int(self.fault == 'stale'),c,b), status, cuboid(), 4.)

    def close(self):
        pass


class Transport(TestCase):
    @staticmethod
    def run_fake(s, fault):
        s._pipe = FakePipe(fault)
        s._worker, s._stop = mock.Mock(), mock.Mock()
        s._worker.is_alive.return_value = False
        raw = s._buf = bytearray(p.channel.SIZE)
        src = p.channel._planes(bytearray([1])*p.channel.SIZE)
        ev = SimpleNamespace(observed=src[:2], eyes=src[2:])
        def wall():
            if fault == 'crc':
                raw[-1] ^= 1
            return cuboid(), {}
        def cut(where):
            if fault == 'cut':
                raise p.channel.Retired(where)
        try:
            return s._search(None, ev, (), wall, {}, cut)
        finally:
            if any(raw):
                raise AssertionError('unwiped_slot')

    def test_reply_identity_and_cleanup(self):
        for f in ('stale','timeout','crc','refuse','retired','cut'):
            with self.subTest(fault=f):
                s = p.Session()
                with self.assertRaises((RuntimeError,p.channel.Retired)):
                    self.run_fake(s,f)
                self.assertIsNone(s._pipe)
                self.assertIsNone(s._worker)
                self.assertIsNone(s._buf)

    def test_successful_handoff(self):
        s = p.Session()
        self.assertEqual(self.run_fake(s,None)['method'], 'top')
        self.assertEqual(s._ticket,1)
        self.assertIsNotNone(s._pipe)
        s._shutdown()


if __name__ == '__main__':
    main()
