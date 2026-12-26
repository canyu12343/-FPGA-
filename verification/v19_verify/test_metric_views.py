"""Kinematics and conflicting evidence checks for the simultaneous fit."""
import unittest
from unittest.mock import patch
from types import SimpleNamespace

import metric_runtime
if __name__ == "__main__":
    metric_runtime.single_worker()

from test_metric import ideal_measurements, np
from geometry_v11.quality import slabs
from geometry_v11.v19 import metric_fit
import metric_views as views
import metric_components as components
from metric_budget import overlap


class CommonTests(unittest.TestCase):
    def test_contact_needs_two_real_walls_and_both_time_windows(self):
        state, pose, strokes, cloud = ideal_measurements()
        chart = SimpleNamespace(n=state.chart.n, h=state.chart.h, cam=pose.cam,
                                B=pose.cam["baseline_mm"])
        with patch.object(components.metric_lines, "locate", return_value=strokes), \
                patch.object(components.metric_native, "samples", return_value=cloud):
            audit = components.direct_contact(chart, state.evidence, dict(corners=pose.points()))
            self.assertLess(audit["contact_max_mm"], 1.e-7)
            self.assertEqual(audit["contact_n"], 16)
            chart.h *= 1.2
            with self.assertRaisesRegex(ValueError, "contact_above_ground"):
                components.direct_contact(chart, state.evidence, dict(corners=pose.points()))
            chart.h = state.chart.h
            cloud.records[:] = [r for r in cloud.records if r[0] == 1]
            with self.assertRaisesRegex(ValueError, "incomplete_contact_windows"):
                components.direct_contact(chart, state.evidence, dict(corners=pose.points()))

    def test_uniform_rescaling_bound(self):
        # Isotropic expansion implies a cubic volume change and can be
        # inverted, whereas a contradictory range or edge cannot.
        same = [4., 4., 4., 100.*(1.04**3-1.)]
        self.assertTrue(overlap(same + [4.], 1.))
        self.assertFalse(overlap(same + [-4.], 1.))
        self.assertFalse(overlap([1., -1., 0.], 1.))
        self.assertFalse(overlap([0., 0., 0., 8.], 1.))

    def test_opposing_witnesses_cannot_be_outvoted(self):
        h = np.stack([np.eye(3)]*3)
        g = np.array([[100., 0., 0.], [-.01, 0., 0.], [0., 40., 0.]])
        with self.assertRaisesRegex(ValueError, "incompatible_witnesses"):
            views.direction(h, g, np.ones(3))

    def test_duplicate_directions_are_safe(self):
        h = np.stack([np.eye(3)]*4)
        g = np.array([[1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [.5, 0., 0.]])
        step, weights = views.direction(h, g, np.ones(3))
        self.assertTrue((g@step < 0.).all())
        self.assertAlmostEqual(weights.sum(), 1.)
        self.assertAlmostEqual(step[1], 0., places=7)
        self.assertAlmostEqual(step[2], 0., places=7)

    def test_actual_multi_view_reduction(self):
        state, pose, strokes, cloud = ideal_measurements()
        ev = state.evidence
        system = slabs.preparation(state.chart, ev.eyes, *ev.observed, state.proposal,
                                   photometry=False)
        measurements = metric_fit.Study(pose, state.chart, strokes, cloud, [])
        test = views.construct(measurements, system)
        self.assertFalse(test.height)
        offset = np.array([1., -.9, .05, .001, .2, .2])
        moved = pose.step(test.basis(pose)[0]@offset)
        accepted, checks = test.fit(moved)
        self.assertTrue(all(g > 0. for g in checks["gain"]))
        self.assertAlmostEqual(accepted.side[0], pose.side[0], places=7)
        self.assertLess(np.linalg.norm(accepted.points()-pose.points()),
                        np.linalg.norm(moved.points()-pose.points()))

    def test_no_movement_without_native_cells(self):
        state, pose, strokes, cloud = ideal_measurements()
        cloud.records.clear()
        study = metric_fit.Study(pose, state.chart, strokes, cloud, [])
        with self.assertRaisesRegex(ValueError, "empty_native_fold"):
            views.construct(study, None)


if __name__ == "__main__":
    unittest.main()
