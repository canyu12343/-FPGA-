"""Synthetic unit checks for the provisional measurement path."""
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import itertools

import guided_trial as lab
from camera import np
from geometry_v11.v21 import guided as g

CAM = dict(fx=613.25,fy=613.25,cx=320.,cy=240.,baseline_mm=30.185,d_cx=0.,
           width=640,height=480)


def cube(scale=1.):
    s = np.array([[0.,-120.,0.],[207.,0.,0.],[0.,0.,100.]])*scale
    pts = (((np.arange(8)[:,None]&np.array([1,2,4]))>0).astype(int)-.5)@s
    return pts+[CAM['baseline_mm']/2.,5.,740.]


def fake_cam(turn=0.):
    base = g.next_view.parse_corners_to_box(cube())
    pts = g.next_view.rotate_box(base,turn).corners_3d()
    return g.measure.geometry(base.dims_mm,pts,CAM)


def fake(start=0):
    return tuple(dict(raw_left=np.array([start+i]),raw_right=np.array([start+i+8]))
                 for i in range(8))


def linked(a,b,swap=False):
    mapping = tuple(i^2 for i in range(8)) if swap else tuple(range(8))
    return g.faces.Link(a,b,(),(0,1,2),mapping)


class Sequence(unittest.TestCase):
    def test_ready(self):
        self.assertEqual(g.target(None,CAM,[])['action'],'reposition')
        self.assertEqual(len(g.signature(fake())),16)
        frames = fake()
        frames[6]['raw_right'] = frames[1]['raw_right']
        with self.assertRaisesRegex(ValueError,'repeated_eye'):
            g.signature(frames)

    def test_distinct_commands_and_arrival(self):
        for turn in (-35.,20.,55.):
            request = dict(action='turn',delta_deg=turn,tolerance_deg=5.)
            self.assertAlmostEqual(g.check_turn(cube(),fake_cam(turn)['corners'],CAM,request),
                                   turn,places=7)
            with self.assertRaisesRegex(ValueError,'turn_missed'):
                g.check_turn(cube(),fake_cam(-turn)['corners'],CAM,request)

    def test_registration_needs_direct_agreement(self):
        views = [g.Station(cube(),(),None) for _ in range(3)]
        links = tuple(linked(*ij) for ij in itertools.combinations(range(3),2))
        with patch.object(g.faces,'links',return_value=links):
            self.assertTrue(g.close_loop(views))
            with self.assertRaisesRegex(ValueError,'different_print_size'):
                g.close_loop([*views[:2],g.Station(cube(1.09),(),None)])
        with patch.object(g.faces,'links',return_value=links[:2]):
            with self.assertRaisesRegex(ValueError,'missing_print_link'):
                g.close_loop(views)
        with patch.object(g.faces,'links',return_value=links[:2]+(linked(1,2,True),)):
            with self.assertRaisesRegex(ValueError,'permutation_cycle'):
                g.close_loop(views)

    def mock_sensor(self,route):
        for func,result in (('evidence',(None,None,None)),('nominate',fake_cam()),
                            ('confirm',fake_cam())):
            self.enterContext(patch.object(g.assess,func,return_value=result))
        self.enterContext(patch.object(g,'save',return_value=None))
        self.enterContext(patch.object(g,'target',side_effect=lambda *a:dict(
            action='turn',delta_deg=35.,tolerance_deg=5.)))
        receipt = route.observe(fake(),CAM)
        self.assertIsNotNone(receipt['local'])
        self.assertFalse(receipt['trace']['metric_authorized'])
        self.assertFalse(receipt['trace']['identity_verified'])
        receipt['command']['delta_deg'] = 0.
        self.assertEqual(route._command['delta_deg'],35.)

    def test_replay_is_terminal(self):
        route = g.Route()
        self.mock_sensor(route)
        ans = route.observe(fake(),CAM)
        self.assertEqual(ans['trace']['reason'],'reused_exposure')
        self.assertIsNone(ans['local'])
        self.assertIsNone(ans['revised'])
        self.assertFalse(route._seen)
        with self.assertRaisesRegex(RuntimeError,'closed_route'):
            route.observe(fake(90),CAM)

    def test_changed_calibration(self):
        route = g.Route()
        self.mock_sensor(route)
        ans = route.observe(fake(33),dict(CAM,fx=655.))
        self.assertIsNone(ans['local'])
        self.assertEqual(ans['trace']['reason'],'camera_changed')

    def test_no_angular_progress(self):
        route = g.Route()
        self.mock_sensor(route)
        ans = route.observe(fake(33),CAM)
        self.assertEqual(ans['trace']['reason'],'turn_missed')
        self.assertIsNone(ans['local'])

    def test_terminal_loss_stays_lost(self):
        m = dict(model=True,sides=True,five=True,volume=True)
        no = {k:False for k in m}
        def row(t):
            return dict(reason='observed',local=t,panel=t,transfer='not_attempted',
                        occluded=False,clipped=False)
        with patch.object(lab.trial,'budget',return_value=12.):
            result = lab.totals([dict(trail=[row(m),row(no)],width=640)])
        self.assertEqual(result['results']['rechecked']['five'],0)
        self.assertEqual(result['results']['last']['loss'],1)


if __name__=='__main__':
    unittest.main()
