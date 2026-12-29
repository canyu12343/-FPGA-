"""Synthetic only. No replay, file, camera or label access."""
from dataclasses import replace
from itertools import combinations
import json
import unittest

import pooled_probe
import pooled
from test_print_metric import CAM, POSES, analytical_graph, np
from surface_metric import Refusal, SPREAD_LIMIT, train


def link(beta=(.23, 0.), split=0., poses=POSES[:2]):
    return analytical_graph(beta, split=split, quantize=False, poses=poses)[0, 1]


def independent(*edges):
    return {(2*i, 2*i+1):edge for i, edge in enumerate(edges)}


def collect(graph):
    return tuple(pooled.Group.build(nodes, graph) for nodes in pooled.components(graph))


class Splits(unittest.TestCase):
    def test_identical_triangle_counts_can_have_one_or_four_components(self):
        six = set(combinations(range(6), 2)) - {(0, 1), (2, 3)}
        five = set(combinations((6, 7, 8), 2)) | set(combinations((8, 9, 10), 2))
        base = six | five
        sparse = pooled_probe.preflight(list(base | {(11, 12), (13, 14)}))
        self.assertEqual(sparse["component_sizes"], [2, 2, 5, 6])
        self.assertNotIn("stopped", sparse)
        connected = pooled_probe.preflight(list(base | {(5, 6), (10, 11)}))
        self.assertEqual(connected["stopped"], "too_few_components")
        self.assertEqual(connected["arms"], {})

    def test_missing_bridge_cannot_create_a_holdout(self):
        edge = link()
        graph = independent(edge, edge, edge)
        graph[1, 2] = replace(edge, walls=())
        result = pooled.compare(graph)
        self.assertEqual(result["components"], 2)
        self.assertEqual(result["measured_pairs"], 3)
        self.assertEqual(result["stopped"], "too_few_components")
        graph[6, 7] = replace(edge, walls=())
        result = pooled.compare(graph)
        self.assertEqual(result["stopped"], "incomplete_component_evidence")
        self.assertEqual(result["rejected_components"], {"no_measured_component":1})
        self.assertFalse(result["arms"])

    def test_equal_pose_component_weights_and_shared_visit_veto(self):
        edge = link()
        graph = {(0, 1):edge, (1, 2):edge, (2, 3):edge, (4, 5):edge, (6, 7):edge}
        groups = collect(graph)
        np.testing.assert_allclose(groups[0].weights, [.375, .25, .375])
        training = pooled.training(groups, 2)
        _, weights = pooled.weighted(training)
        n = len(edge.patches[0].xy)
        np.testing.assert_allclose(weights.reshape(4, n).sum(1), [.1875, .125, .1875, .50])
        with self.assertRaisesRegex(Refusal, "shared_visit"):
            pooled.training((groups[0], groups[0], groups[2]), 0)
        with self.assertRaisesRegex(Refusal, "too_few_training_components"):
            pooled.training(groups[:2], 0)

    def test_unmeasured_edge_preserves_signed_cycle(self):
        edge = link()
        wrong = replace(edge, mapping=tuple(k^2 for k in range(8)), walls=())
        graph = {(0,1):edge, (1,2):edge, (2,3):edge, (0,3):wrong, (4,5):edge, (6,7):edge}
        result = pooled.compare(graph)
        self.assertEqual(result["rejected_components"], {"inconsistent_signed_cycle":1})
        self.assertFalse(result["arms"])
        with self.assertRaisesRegex(Refusal, "invalid_direct_pair"):
            pooled.components([(1,2), (2,1)])


class Estimation(unittest.TestCase):
    def test_joint_recovery_for_both_arms(self):
        for arm, beta in (("offset", (.23, 0.)), ("field", (.20, .35))):
            graph = independent(*(link(beta, poses=pair) for pair in combinations(POSES, 2)))
            result = pooled.compare(graph)
            json.dumps(result, allow_nan=False)
            out = result["arms"][arm]
            self.assertEqual(out["decisions"], {"every_link_improved":3})
            self.assertTrue(out["all_measured_links_improved_and_repeat"])
            np.testing.assert_allclose(out["held_beta_px"], [beta]*3, atol=2.e-6)
            self.assertLess(out["max_fold_difference_px"], SPREAD_LIMIT)

    def test_opposing_temporal_errors_can_cancel_but_common_drift_cannot(self):
        a, b = link(split=.04), link(split=-.04)
        for edge in (a, b):
            with self.assertRaisesRegex(Refusal, "temporal_disagreement"):
                train(edge.patches, "offset")
        balanced = pooled.compare(independent(a, b, a, b))["arms"]["offset"]
        self.assertEqual(balanced["strict_folds"], 4)
        self.assertLess(balanced["temporal_spread_px"][2], SPREAD_LIMIT)
        common = pooled.compare(independent(a, a, a))["arms"]["offset"]
        self.assertEqual(common["decisions"], {"train_temporal_disagreement":3})
        self.assertEqual(common["strict_folds"], 0)
        self.assertIsNone(common["held_beta_px"])
        self.assertIsNone(common["paired"]["delta"])
        self.assertFalse(common["all_measured_links_improved_and_repeat"])

    def test_held_information_cannot_move_fit_or_choose_a_better_arm(self):
        a, b, c = link(), link(poses=POSES[1:]), link(beta=(-.55, 0.))
        groups = collect(independent(a, b, a))
        changed = collect(independent(a, b, c))
        before = pooled.freeze(pooled.training(groups, 2), "offset")
        after = pooled.freeze(pooled.training(changed, 2), "offset")
        np.testing.assert_array_equal(before[0], after[0])
        self.assertEqual(before[1:], after[1:])
        self.assertTrue(pooled._held(groups[2], before[0])[3])
        self.assertFalse(pooled._held(changed[2], after[0])[3])
        out = pooled.compare(independent(a, b, c))["arms"]["offset"]
        self.assertFalse(out["all_measured_links_improved_and_repeat"])
        self.assertEqual(sum(out["decisions"].values()), 3)

    def test_repeated_uninformative_geometry_and_camera_change(self):
        flat = link(poses=(POSES[0], POSES[0]))
        both = pooled.compare(independent(flat, flat, flat))["arms"]
        for branch in both.values():
            self.assertEqual(branch["decisions"], {"train_unobservable_field":3})
            self.assertFalse(branch["all_measured_links_improved_and_repeat"])
        edge = link()
        p = edge.patches[0]
        other = replace(CAM, baseline_mm=CAM.baseline_mm*1.1)
        p2 = replace(p, a=replace(p.a, camera=other), b=replace(p.b, camera=other))
        changed = replace(edge, walls=(replace(edge.walls[0], patch=p2),))
        with self.assertRaisesRegex(Refusal, "mixed_calibration"):
            pooled.compare(independent(edge, edge, changed))


if __name__ == "__main__":
    unittest.main(verbosity=2)
