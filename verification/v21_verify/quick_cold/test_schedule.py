"""Synthetic fault injection for early lid work. No board or files needed."""
import sys
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'paired_cold'))
from test_paired import FakePipe, cuboid, p, cam
from geometry_v11.v21 import quick_cold as fast


def simulate(fault):
    # Avoid loading a compiler, DLL, child or device even on a non-Windows checkout.
    s = fast.Session.__new__(fast.Session)
    p.Session.__init__(s)
    s._pipe = FakePipe(fault)
    s._worker,s._stop = Mock(),Mock()
    s._worker.is_alive.return_value = False
    raw = s._buf = bytearray(p.channel.SIZE)
    src = p.channel._planes(bytearray([9])*p.channel.SIZE)
    ev = SimpleNamespace(observed=src[:2],eyes=src[2:])
    trace = {}

    def parent():
        assert s._pipe.tag[0]==1 and s._pipe.tag[2] is True
        if fault=='half':
            return ValueError('inconsistent_floor'),None
        if fault=='no_floor':
            return None,cuboid()
        if fault=='cut':
            raise p.channel.Retired('floor_half')
        if fault=='changed':
            raw[-1] ^= 1
        trace['floor_observed'] = True
        return None,dict(ms=5.,reason='no_corner')

    try:
        return s._exchange(None,ev,parent,trace)
    finally:
        if any(raw):
            raise AssertionError('unwiped_slot')
        if fault not in ('ok','half','no_floor') and s._worker is not None:
            raise AssertionError('failed_session_reused')
        s._shutdown()


class Guard(unittest.TestCase):
    def test_lid_may_win_only_after_proof(self):
        self.assertEqual(simulate('ok')['method'],'top')

    def test_successful_lid_never_bypasses_floor(self):
        with self.assertRaisesRegex(ValueError,'inconsistent_floor'):
            simulate('half')
        with self.assertRaisesRegex(RuntimeError,'unchecked_floor'):
            simulate('no_floor')

    def test_cancellation_and_wire_faults(self):
        for reason in ('cut','changed','refuse','stale','timeout','retired'):
            with self.subTest(reason=reason),self.assertRaises((RuntimeError,p.channel.Retired)):
                simulate(reason)

    def test_two_independent_checks(self):
        plane = p.np.array([0.,1.,1.])
        info = dict(sigma_px=.02)
        result = fast.ground.agree(plane,info,[plane,plane],cam,.3)
        self.assertEqual(result['split_error_px'],[0.,0.])
        for bad in ([plane],[plane,plane+3.],[plane+2.,plane],[p.np.full(3,p.np.nan),plane]):
            with self.subTest(halves=len(bad)),self.assertRaises(ValueError):
                fast.ground.agree(plane,info,bad,cam,.3)
        with self.assertRaisesRegex(ValueError,'moved_surface'):
            fast.ground.agree(plane,info,[plane,plane],cam,1.01)

    def test_first_max_including_tile_boundary(self):
        rays = p.np.ones((6,3))
        v = p.np.ones(6)
        n = p.np.ones((385,3))
        n[[191,192,384],1] = 10.
        self.assertEqual(fast.ground.choose(n,rays,v,v,v,lambda r,g,*a:g[:,1]),191)


if __name__ == '__main__':
    unittest.main()
