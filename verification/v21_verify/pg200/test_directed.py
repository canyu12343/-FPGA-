"""The planner cannot grade from a label, a future pose or a stale snapshot."""
import unittest
from unittest.mock import patch

import directed_trial as d
from camera import cases, np


class Causality(unittest.TestCase):
    def test_sign_and_center(self):
        case = cases()[0]
        _,gt = d.optics(case,640,d.B_SHORT)
        start = d.next_view.parse_corners_to_box(gt['corners'])
        for delta in (-35.,40.):
            _,turned = d.optics(case.rotate(delta),640,d.B_SHORT)
            goal = d.next_view.rotate_box(start,delta)
            xyz = goal.corners_3d()
            # The two libraries number L/W differently. Compare as a set.
            distance = np.linalg.norm(xyz[:,None,:]-turned['corners'][None,:,:],axis=2)
            self.assertEqual(len(np.unique(np.argmin(distance,axis=1))),8)
            self.assertLess(np.min(distance,axis=1).max(),1.e-6)
            np.testing.assert_allclose(start.bottom_center_mm,goal.bottom_center_mm)

    def test_unavailable(self):
        with patch.object(d.next_view,'propose',side_effect=AssertionError):
            self.assertEqual(set(d.views(None,{}).values()),{('no_seed',0.)})

    def test_committed_turn_before_render(self):
        target = cases()[0]
        calls = []
        geometry = dict(corners=np.arange(24).reshape(8,3).tolist())
        opaque = object()
        def decision(a,b):
            # Even if no first-stop confirmation, only the geometric seed
            # is used for advice. It never carries a metric result.
            np.testing.assert_array_equal(a,geometry['corners'])
            self.assertIs(b,opaque)
            calls.append('advised')
            return dict(action='turn',delta_deg=35.,advisory_only=True,metric_authorized=False,
                        accuracy_verified=False,measurement_pass=False)
        def take(scene,width,t):
            calls.append(('capture',t))
            self.assertEqual(width,640)
            if t:
                self.assertIn('advised',calls)
            return (geometry if not t else None,None,'not_confirmed'),opaque,dict(clipped=False,hidden=False)
        with patch.object(d,'capture',side_effect=take), patch.object(d.next_view,'propose',side_effect=decision):
            row = d.examine(target,640)
        # +35 and guided shared identical light and injected error.
        self.assertEqual(calls,[('capture',0),'advised',('capture',1),('capture',1)])
        self.assertFalse(row['initial']['model'])
        self.assertFalse(any(r['model'] for r in row['after'].values()))
        self.assertEqual(row['after']['plus35'],row['after']['guided'])

    def test_turn_failure_kept(self):
        def grade(ok,clip=False):
            return dict(seed=ok,model=ok,sides=ok,volume=ok,five=ok,occluded=False,clipped=clip)
        def outcome(ok,after,clip=False):
            return dict(width=640,initial=grade(ok,clip),
                        after={k:grade(after) for k in ('guided','minus35','plus35')},
                        actions=dict(guided=('turn',25.)),advice_ms=4.)
        with patch.object(d.trial,'budget',return_value=1.):
            row = d.totals([outcome(True,False),outcome(False,True),outcome(True,True,True)])
        self.assertEqual((row['full_view'],row['adverse'],row['adverse_seeds']),(2,1,1))
        guided = row['results']['guided']
        self.assertEqual((guided['five'], guided['five_gain'], guided['five_loss']),(1,1,1))
        self.assertIs(row['metric_authorized'],False)


if __name__=='__main__':
    unittest.main()
