"""Independent geometric identities, absent evidence and new vetoes."""
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import metric_runtime

if __name__ == "__main__":
    metric_runtime.single_worker()

from dev_roll import np
from geometry_v11.joint import lines
from geometry_v11.optics import projective as pg
from geometry_v11.v19 import metric, metric_axis, metric_fit, metric_lines, metric_native
import metric_interval as lid
from precision_test import scene


def ideal_measurements():
    state, _, shape = scene()
    p = shape.points()
    cam = shape.cam
    q = lines.projection(p, cam)
    strokes = []
    for a, b, _ in lines.visible(p, cam):
        t = np.linspace(.1, .9, 34)
        sample = q[:, a:a+1]+t[:, None]*(q[:, b:b+1]-q[:, a:a+1])
        n = np.cross(np.c_[q[:, a], np.ones(2)], np.c_[q[:, b], np.ones(2)])
        n /= np.linalg.norm(n[:, :2], axis=1)[:, None]
        strokes.append(metric_lines.Stroke((a, b), sample, np.ones(len(t), bool),
                                           .25, 32., None, None, n))
    faces = lines.facing(p, cam)
    indices = np.where(faces[1], lines.BITS, 0)
    grid = np.linspace(.14, .86, 5)
    u, v = np.stack(np.meshgrid(grid, grid)).reshape(2, -1)
    raw = []
    for axis, bit in enumerate(lines.BITS):
        if not faces[:, axis].any():
            continue
        i, j = lines.BITS[lines.BITS != bit]
        body = p[indices[axis]]+u[:, None]*(p[i]-p[0])+v[:, None]*(p[j]-p[0])
        depth = body[:, 2]
        q = cam["fx"]*cam["baseline_mm"]/depth
        data = np.column_stack([body/depth[:, None], np.full(len(q), axis), q, np.ones(len(q))])
        raw.extend([(half, axis, data.copy()) for half in (1, 2)])
    return state, shape, strokes, metric_native.Interior(indices, raw)


class MetricTests(unittest.TestCase):
    def test_three_exact_constructions(self):
        state, shape, strokes, evidence = ideal_measurements()
        up = state.chart.n
        heights = metric_native.height_votes(evidence, strokes, shape, up)
        self.assertEqual(len(heights), 4)
        for row in heights:
            np.testing.assert_allclose(row["height_mm"], shape.side[0], atol=1.e-8)
        chords = metric_native.intersections(strokes, shape.cam, up)
        self.assertEqual(sum(len(i["estimates"]) for i in chords), 4)
        for pair in chords:
            for line in pair["estimates"]:
                self.assertAlmostEqual(line["transverse_mm"], 0., places=7)
                self.assertAlmostEqual(line["height_mm"], shape.side[0], places=7)
        votes = metric_native.span_votes(evidence, strokes, shape)
        self.assertEqual(len(votes), 12)
        for v in votes:
            np.testing.assert_allclose(v["mm"], shape.side[v["axis"]], atol=1.e-8)

    def test_height_independent_of_prior_orientation_and_intercept(self):
        state, shape, strokes, evidence = ideal_measurements()
        step = np.r_[.2, -.1, .23, state.chart.n*.12, 4.5, -8., 3.]
        moved = shape.step(step)
        self.assertGreater(abs(moved.side[0]-shape.side[0]), .5)
        votes = metric_native.height_votes(evidence, strokes, moved, state.chart.n)
        self.assertEqual(len(votes), 4)
        for row in votes:
            np.testing.assert_allclose(row["height_mm"], shape.side[0], atol=1.e-8)

    def test_no_hovering_height_from_one_half(self):
        state, shape, strokes, evidence = ideal_measurements()
        cut = replace(evidence, records=[r for r in evidence.records if r[0] == 1])
        heights = metric_native.height_votes(cut, strokes, shape, state.chart.n)
        test = metric_fit.Study(shape, state.chart, strokes, cut, heights)
        self.assertEqual(metric._height(test)["status"], "no_complete_wall")
        with self.assertRaisesRegex(ValueError, "empty_native_fold"):
            test.fit()

    def test_q6_is_never_replaced_by_optical_volume(self):
        state, shape, strokes, evidence = ideal_measurements()
        cut = replace(evidence, records=[])
        self.assertFalse(metric_native.height_votes(cut, strokes, shape, state.chart.n))
        self.assertFalse(metric_native.span_votes(cut, strokes, shape))
        self.assertTrue(metric_native.intersections(strokes, shape.cam, state.chart.n))

    def test_optical_hold_when_roof_is_hidden(self):
        state, shape, strokes, evidence = ideal_measurements()
        cut = [s for s in strokes if not (s.ends[0] & s.ends[1] & 1)]
        self.assertFalse(metric_native.height_votes(evidence, cut, shape, state.chart.n))
        self.assertFalse(metric_native.intersections(cut, shape.cam, state.chart.n))
        for delta in (.15, -.4):
            x = np.array([.1, .2, delta, .01, .1, -.2])
            changed = shape.step(metric_fit.basis(shape, False)@x)
            self.assertAlmostEqual(changed.side[0], shape.side[0], places=10)

    def test_left_right_disagreement(self):
        state, shape, strokes, evidence = ideal_measurements()
        heights = metric_native.height_votes(evidence, strokes, shape, state.chart.n)
        heights[-1]["height_mm"][0] += 8.
        test = metric_fit.Study(shape, state.chart, strokes, evidence, heights)
        self.assertEqual(metric._height(test)["status"], "inconsistent_endpoints")

    def test_joint_solution_has_no_drift_in_exact_case(self):
        state, shape, strokes, evidence = ideal_measurements()
        test = metric_fit.Study(shape, state.chart, strokes, evidence, [True])
        accepted, checks = test.fit()
        np.testing.assert_allclose(accepted.points(), shape.points(), atol=1.e-8)
        self.assertLess(checks["split_shift_px"], 1.e-8)
        self.assertTrue(all(np.isfinite(checks["spread_mm"])))

    def test_flat_eye_and_cold_hint_are_not_measurements(self):
        state, _, shape = scene()
        flat = np.zeros_like(state.evidence.eyes[0])
        self.assertFalse(metric_lines.locate((flat, state.evidence.eyes[1]), shape))
        state.trace["floor_observed"] = False
        item, audit = metric.enhance(state, state.proposal)
        self.assertIs(item, state.proposal)
        self.assertEqual(audit["reason"], "unobserved_floor")

    def test_revalidation_veto_cannot_be_swallowed(self):
        state, _, _ = scene()
        state.trace = {}
        other = SimpleNamespace(chart=state.chart, evidence=object())
        with self.assertRaisesRegex(ValueError, "unrelated_metric_baseline"):
            metric.install(state, other, ())
        with patch.object(metric, "enhance", return_value=(state.proposal, dict(applied=True))), \
                patch.object(metric.current, "Refit", side_effect=ValueError("no_wall")):
            with self.assertRaisesRegex(ValueError, "no_wall"):
                metric.install(state, state, ())

    def test_preserve_visible_face_without_changing_other_spans(self):
        _, shape, _, evidence = ideal_measurements()
        system = SimpleNamespace(data=evidence.subset(None))
        for axis, bit in enumerate(lines.BITS):
            direction = metric_axis.constrained_direction(shape, system, axis)
            adjusted = metric_axis.moved(shape, axis, direction, 4.)
            visible = (np.arange(8) & bit) == evidence.index[axis]
            np.testing.assert_allclose(adjusted.points()[visible], shape.points()[visible], atol=1.e-8)
            np.testing.assert_allclose(adjusted.side-shape.side, 4.*np.eye(3)[axis])

    def test_symmetric_edge_motion_never_moves_center(self):
        _, shape, _, _ = ideal_measurements()
        system = SimpleNamespace(data=SimpleNamespace(counts=(5, 0, 5)))
        direction = metric_axis.constrained_direction(shape, system, 1)
        adjusted = metric_axis.moved(shape, 1, direction, 2.4)
        np.testing.assert_array_equal(adjusted.center, shape.center)

    def test_no_adjustment_for_exact_plane_or_missing_half(self):
        state, shape, strokes, evidence = ideal_measurements()
        height = metric_native.height_votes(evidence, strokes, shape, state.chart.n)
        study = metric_fit.Study(shape, state.chart, strokes, evidence, height)
        details = metric_axis.corroborate(study)
        self.assertEqual(len(details), 3)
        self.assertTrue(all(i["repeat"] and not i["resolved"] for i in details))
        cut = replace(evidence, records=[r for r in evidence.records if r[0] == 1])
        self.assertFalse(metric_axis.corroborate(replace(study, cloud=cut)))


def shallow(height_change=0.):
    angle = .19
    c, s = np.cos(angle), np.sin(angle)
    cam = dict(fx=658., fy=629., cx=321., cy=238., d_cx=.22, baseline_mm=31.)
    axes = np.array([[0., -c, -s], [1., 0., 0.], [0., -s, c]])
    center = np.array([15.5, 14., 1850.])+.5*height_change*axes[0]
    return pg.Pose(center, axes, np.array([168.+height_change, 308., 71.]), cam)


class IntervalTests(unittest.TestCase):
    def test_front_and_back_are_bounds_not_two_measurements(self):
        pose = shallow()
        x, lo, hi = lid.sections(pose)
        for y in (lo, .25*lo+.75*hi, hi):
            lower, upper, valid = lid.intersect(pose, x, y)
            self.assertTrue(valid.all())
            self.assertLessEqual(lower.max(), 1.e-7)
            self.assertGreaterEqual(upper.min(), -1.e-7)
            active = np.ones(x.shape[1], bool)
            test = lid.bounds(pose, x, y, active)
            self.assertEqual(test["delta_mm"], 0.)

    def test_both_eyes_exclude_proposed_height(self):
        pose = shallow()
        x, lo, _ = lid.sections(pose)
        too_short = shallow(-9.)
        active = np.ones(x.shape[1], bool)
        check = lid.bounds(too_short, x, lo, active)
        self.assertGreater(check["delta_mm"], 0.)
        self.assertLessEqual(check["delta_mm"], 9.)
        self.assertGreater(check["compatible"][1], 9.)

    def test_no_single_eye_interval_bias(self):
        pose = shallow()
        x, lo, hi = lid.sections(pose)
        y = (lo+hi)*.5
        y[1] -= 14.
        with self.assertRaisesRegex(ValueError, "inconsistent_interval"):
            lid.bounds(pose, x, y, np.ones(x.shape[1], bool))
        with self.assertRaisesRegex(ValueError, "weak_merged_transition"):
            lid.bounds(pose, x, hi, np.zeros(x.shape[1], bool))

    def test_hidden_top_and_inverted_photometry(self):
        visible = shallow()
        x, lo, hi = lid.sections(visible)
        y = np.arange(480)[:, None]
        image = np.tile(np.where(y < lo.mean(), 200, 15).astype("u1"), (1, 640))
        _, ok = lid.positions((image, 255-image), x, lo, hi)
        self.assertFalse(ok.any())
        with self.assertRaisesRegex(ValueError, "no_visible_top"):
            lid.sections(shallow(400.))


if __name__ == "__main__":
    unittest.main()
