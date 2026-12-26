"""Exact identity, plumb-line alignment and marker displacement controls."""
import unittest
from unittest.mock import patch
from types import SimpleNamespace

import metric_runtime
if __name__ == "__main__":
    metric_runtime.single_worker()

from dev_roll import np
from geometry_v11 import turn, field_corner
import metric_pivot
import metric_regions


def example():
    camera = dict(fx=620., fy=618., cx=317., cy=239., d_cx=.08, baseline_mm=30.)
    def face(token, width, hidden):
        z = 1050.-.5*hidden
        return dict(frame=dict(id=token, tick=token, crc=token, cal="test", epoch="test"),
                    xyz=[15., 0., z], u=[1., 0., 0.], v=[0., 1., 0.], n=[0., 0., 1.],
                    span=width, rise=115., samples=8, spread_mm=[0., 0.], scale=z/camera["fx"])
    return face("A", 190., 83.), face("B", 83., 190.), camera


class RotationTests(unittest.TestCase):
    def test_multiple_confirmed_faces_are_not_ranked_by_size(self):
        regions = [SimpleNamespace(x=np.zeros(n)) for n in (100, 900)]
        with patch.object(metric_pivot, "previous", return_value={}):
            report = metric_regions.diagnose(regions, (), None, None, method="panel")
        self.assertEqual(report["reason"], "multiple_verified_fronts")
        self.assertEqual(report["eligible"], 2)

    def test_rejected_regions_cannot_certify_a_face(self):
        regions = [SimpleNamespace(x=np.zeros(n)) for n in (64, 120)]
        with patch.object(metric_pivot, "previous", side_effect=ValueError("not_upright")):
            report = metric_regions.diagnose(regions, (), None, None, method="panel")
        self.assertEqual(report["reason"], "no_verified_front")
        self.assertEqual(report["veto"], {"not_upright": 2})

    def test_chart_alignment_conserves_original_disparity_rays(self):
        _, _, cam = example()
        c = field_corner.Chart((np.array([0., -.96, -.28]), 400.), cam)
        a, b = np.meshgrid(np.arange(-45., 46., 2.), np.arange(5., 105., 3.))
        x, rise = a.ravel(), b.ravel()
        for angle in (-.24, .0, .19):
            d = 17.*(np.cos(angle)+np.sin(angle)*x/c.F)
            y = d*c.h/c.B-rise
            uv = c.project(x, y, d, 0)
            raw = metric_pivot.Front(c, x, y, d, rise, *uv.T.astype("i"))
            corrected = metric_regions.align(raw)
            np.testing.assert_allclose(corrected.d, 17., atol=1.e-8)
            np.testing.assert_allclose(corrected.chart.n, c.n)
            for eye in (0, 1):
                given = c.project(x, y, d, eye)
                actual = corrected.chart.project(corrected.x, corrected.y, corrected.d, eye)
                np.testing.assert_allclose(actual, given, atol=1.e-7)

    def test_subpixel_peak_is_local_and_requires_curvature(self):
        x = np.arange(-3., 3.01, .5)
        z = np.stack([20.-(x+.125)**2, -18.+(x-.125)**2, np.full_like(x, 16.)])
        position, used = metric_pivot.maxima_subpixel(z, np.array([1., -1., 1.])[:, None], x, 6)
        np.testing.assert_array_equal(used, [True, True, False])
        np.testing.assert_allclose(position[:2], [-.125, .125])

    def test_equal_centers_and_exchanged_sides(self):
        a, b, camera = example()
        pair = metric_pivot.pair(a, b, camera, confirmed=True)
        np.testing.assert_allclose(pair["box"]["dims"], [190., 83., 115.])
        np.testing.assert_allclose(pair["box"]["xyz"], [15., 0., 1050.])
        self.assertLess(pair["marker_mm"]+pair["range_delta_mm"], 1.e-8)

    def test_joint_solver_with_receding_lid(self):
        a, b, camera = example()
        for face, width in ((a, b["span"]), (b, a["span"])):
            y = 145.
            near = face["xyz"][2]
            # The top silhouette lies on the receding rim of the real
            # box. The lower contact stays on the observed front wall.
            bottom = y+.5*face["rise"]
            top = (y-.5*face["rise"])*near/(near+width)
            face["rise"] = bottom-top
            face["xyz"][1] = .5*(bottom+top)
        result = metric_pivot.coupled(a, b, camera, confirmed=True)
        np.testing.assert_allclose(result["box"]["dims"], [190., 83., 115.])
        np.testing.assert_allclose(result["box"]["xyz"], [15., 145., 1050.])
        self.assertLess(result["optical_px"]+result["native_px"], 1.e-7)

    def test_no_cross_object_least_squares_rescue(self):
        a, b, camera = example()
        b["xyz"][2] += 40.
        with self.assertRaisesRegex(ValueError, "different_range"):
            metric_pivot.coupled(a, b, camera, confirmed=True)

    def test_incompatible_reprojection_keeps_its_own_veto(self):
        a, b, camera = example()
        b["xyz"][0] += 5.8
        metric_pivot.pair(a, b, camera, confirmed=True)
        with self.assertRaisesRegex(ValueError, "turn_reprojection_conflict"):
            metric_pivot.coupled(a, b, camera, confirmed=True)

    def test_requires_operator_confirmation(self):
        a, b, camera = example()
        with self.assertRaisesRegex(ValueError, "confirm_adjacent"):
            metric_pivot.pair(a, b, camera)

    def test_disjoint_exposures_and_same_calibration(self):
        a, b, camera = example()
        b["frame"]["crc"] = a["frame"]["crc"]
        with self.assertRaisesRegex(ValueError, "duplicate_view"):
            metric_pivot.pair(a, b, camera, confirmed=True)
        b["frame"]["cal"] = "changed"
        with self.assertRaisesRegex(ValueError, "different_profile"):
            metric_pivot.pair(a, b, camera, confirmed=True)

    def test_repeated_face_and_conflicting_height(self):
        a, b, camera = example()
        b["rise"] += 12.
        with self.assertRaisesRegex(ValueError, "height_conflict"):
            metric_pivot.pair(a, b, camera, confirmed=True)
        b["span"] = a["span"]
        with self.assertRaisesRegex(ValueError, "similar_views"):
            metric_pivot.pair(a, b, camera, confirmed=True)

    def test_shift_without_height_change(self):
        a, b, camera = example()
        b["xyz"][0] += 11.
        turn.pair(a, b, camera, same_upright_adjacent=True)
        with self.assertRaisesRegex(ValueError, "different_marker"):
            metric_pivot.pair(a, b, camera, confirmed=True)

    def test_new_object_at_other_distance(self):
        a, b, camera = example()
        b["xyz"][2] += 41.
        turn.pair(a, b, camera, same_upright_adjacent=True)
        with self.assertRaisesRegex(ValueError, "different_range"):
            metric_pivot.pair(a, b, camera, confirmed=True)

    def test_no_residual_state_across_trials(self):
        a, b, camera = example()
        valid = metric_pivot.pair(a, b, camera, confirmed=True)
        b["xyz"][2] += 80.
        with self.assertRaisesRegex(ValueError, "different_range"):
            metric_pivot.pair(a, b, camera, confirmed=True)
        self.assertAlmostEqual(valid["box"]["xyz"][2], 1050., places=8)


if __name__ == "__main__":
    unittest.main()
