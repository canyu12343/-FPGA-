"""Small deterministic checks. Neither measurements nor a camera are used."""
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import transfer as t
from test_lines import example

np = t.np


class Transfer(unittest.TestCase):
    def setUp(self):
        a = np.arange(96**2, dtype="f").reshape(96, 96)
        self.p = t.Panel(t.warp.SQUARE, None, a, a+10., .01, .02)

    def test_cyclic_face_convention_and_rejected_mirror(self):
        ids = (5, 7, 3, 1)
        for i in range(4):
            face, turn = t._find({ids: self.p}, ids[i:]+ids[:i])
            self.assertEqual(turn, i)
            m, chip = face.oriented(turn, False)
            xy = t.warp.project(m, t.warp.SQUARE)[0]
            np.testing.assert_allclose(xy, np.roll(t.warp.SQUARE, -i, axis=0), atol=1e-6)
            np.testing.assert_array_equal(chip, t._chip(xy, self.p.chip))
            np.testing.assert_array_equal(face.oriented(i, True)[1], chip+10)
        self.assertEqual(t._find({ids: self.p}, ids[::-1]), (None, None))

    def test_two_sets_of_exposures(self):
        with patch.object(t.warp, "register", return_value=np.eye(3)) as reg:
            t._warp(self.p, self.p, 1, True)
            t._warp(self.p, self.p, 1)
            for x, y in zip(reg.call_args_list[0].args, reg.call_args_list[1].args):
                np.testing.assert_array_equal(x, y+10)

    def test_held_failure_does_not_prune_fit(self):
        ab = example(.2)
        face = (0, 1, 2, 3)
        k = SimpleNamespace(i=0, j=1, patches=[SimpleNamespace(first=face, second=face)])
        group = [{face: replace(self.p, fit=f)} for f in (ab.first, ab.second)]
        with patch.object(t, "_warp", side_effect=[ab.H, t.Refusal("no_warp")]):
            train, check, seen, counts = t._collect([k], group)
        self.assertEqual((len(train), len(check), len(seen)), (1, 0, 2))
        self.assertEqual(counts["reserved_no_warp"], 1)
        out = t.compare(train, check, seen, 1)
        self.assertIn("incomplete_challenge", out["reasons"])
        self.assertFalse(out["warrants_independent_calibration"])

    def test_components_bridge_and_missing(self):
        edges = [SimpleNamespace(i=i, j=j) for i, j in ((0, 3), (8, 9), (1, 2), (1, 0))]
        groups = t._components(edges)
        self.assertCountEqual(groups, [{0, 1, 2, 3}, {8, 9}])
        empty = t.compare([], [], [], 21)
        self.assertIn("incomplete_print_graph", empty["reasons"])
        self.assertIsNone(empty["train"]["bias_px"])

    def test_single_connected_component_never_enough(self):
        edges = [replace(example(.18, tilt=d), i=0, j=j)
                 for j, d in enumerate((.002, -.0019, .0027), 1)]
        out = t.compare(edges, edges, [self.p], 4)
        self.assertEqual(out["leave_one_component_out"]["failures"], {"no_links": 1})
        self.assertIn("incomplete_print_graph", out["reasons"])
        self.assertFalse(out["apply_offset"] or out["publishable"])


if __name__ == "__main__":
    unittest.main()
