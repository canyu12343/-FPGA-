"""Two-stop print checks against the existing synthetic stereo matcher."""
from dataclasses import replace
from itertools import permutations
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"turn_compare"))
from test_identity import CAM, _extract, _shot
import cv2
import numpy as np
from geometry_v11.v20.registration import faces
from geometry_v11.v20.turn_compare import identity


class TestPair(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.views = tuple(_extract(i) for i in range(3))

    def compare(self, a, b, c, expected):
        prints, models = zip(a, b, c)
        early = identity.has_pair(prints[:2], models[:2], CAM)
        graph, _ = identity.link(prints, models, CAM)
        self.assertIs(early, expected)
        self.assertIs(early, 1 in graph[0])
        self.assertIs(early, 0 in graph[1])
        return graph

    def test_every_order_of_a_real_triangle(self):
        for order in permutations(range(3)):
            with self.subTest(order=order):
                self.compare(*(self.views[i] for i in order), expected=True)

    def test_unrelated_or_blank_and_unrelated_third(self):
        a, b, _ = self.views
        for pattern in (97, None):
            with self.subTest(pattern=pattern):
                other = _extract(2, pattern=pattern)
                self.compare(a, other, b, False)
                self.compare(other, a, b, False)
                self.compare(a, b, other, True)

    def test_matching_left_cannot_override_held_right(self):
        raw, model = _shot(2, wrong_held=True)
        wrong = identity.extract(tuple(raw), model, CAM)
        del raw
        a, b, (good, _) = self.views
        common = [(p, q) for p in good.faces for q in wrong.faces if p.index == q.index]
        self.assertTrue(any(np.array_equal(p.left, q.left) and
                            not np.array_equal(p.right, q.right) for p, q in common))
        self.compare(a, (wrong, model), b, False)

    def test_ac_and_bc_cannot_supply_missing_ab(self):
        # Remove only the direct A-B match. Keep the actual A-C and B-C
        # correspondences and let the production graph builder handle them.
        direct = faces.links

        def without_ab(views):
            return tuple(e for e in direct(views) if (e.i, e.j) != (0, 1))

        with patch.object(faces, "links", side_effect=without_ab):
            graph = self.compare(*self.views, expected=False)
            self.assertEqual(graph, {0: {2}, 1: {2}, 2: {0, 1}})

    def test_exact_arity_model_and_camera(self):
        prints, models = zip(*self.views)
        for n, m in ((0, 0), (1, 1), (2, 1), (1, 2), (3, 3), (3, 2), (2, 3)):
            with self.subTest(n=n, m=m), self.assertRaisesRegex(ValueError, "two_prints_required"):
                identity.has_pair(prints[:n], models[:m], CAM)
        with self.assertRaisesRegex(ValueError, "different_print_camera"):
            identity.has_pair(prints[:2], models[:2], dict(CAM, d_cx=.24))
        with self.assertRaisesRegex(ValueError, "different_print_model"):
            identity.has_pair(prints[:2], models[1::-1], CAM)
        with self.assertRaisesRegex(ValueError, "three_prints_required"):
            identity.link(prints[:2], models[:2], CAM)

    def test_one_shared_eye_or_missing_stamp_is_fatal(self):
        (a, ma), (b, mb), _ = self.views
        short = b.exposures - {next(iter(b.exposures))}
        overlap = short | {next(iter(a.exposures))}
        self.assertEqual(len(overlap), 16)
        for stamps in (short, overlap):
            with self.subTest(count=len(stamps)), self.assertRaisesRegex(
                    ValueError, "missing_or_shared_exposure"):
                identity.has_pair((a, replace(b, exposures=stamps)), (ma, mb), CAM)
        with self.assertRaisesRegex(ValueError, "missing_or_shared_exposure"):
            identity.has_pair((a, a), (ma, ma), CAM)

    def test_print_cannot_swap_long_and_short_axes(self):
        (a, ma), (b, mb), _ = self.views
        swapped = tuple((i & 1) + ((i & 2) << 1) + ((i & 4) >> 1) for i in range(8))
        bad = faces.Link(0, 1, (), (0, 2, 1), swapped)
        with patch.object(faces, "links", return_value=(bad,)):
            with self.assertRaisesRegex(ValueError, "print_axis_mismatch"):
                identity.has_pair((a, b), (ma, mb), CAM)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    unittest.main()
