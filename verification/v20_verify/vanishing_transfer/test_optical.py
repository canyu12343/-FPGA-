"""Small analytic images only. No files, device or worker pool."""
import json
import os
import unittest

for name in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[name] = "1"

import cv2
import numpy as np

cv2.setNumThreads(1)

from optical import observe


Y, X = np.mgrid[:156, :264].astype(float)
POLY = np.array([[108, 16], [252, 20], [243, 142], [118, 138]], np.int32)


def ink(x, y, seed=9, gain=1., offset=0.):
    """Continuous aperiodic print, sampled independently by each eye."""
    rng = np.random.default_rng(seed)
    out = np.zeros_like(x)
    for _ in range(14):
        a, b = rng.uniform(-.18, .18, 2)
        out += 14.*np.sin(2.*np.pi*(a*x+b*y)+rng.uniform(-np.pi, np.pi))
    return np.clip(np.rint(128.+gain*out+offset), 0, 255).astype(np.uint8)


LEFT = ink(X, Y)
LEFT.flags.writeable = False


def tilted(a, b, c, dy=.22):
    # Invert uR=(1-a)uL-b*vL-c and vR=vL-dy. The observations are never
    # generated with the interpolation kernel used by the estimator.
    return ink((X+b*(Y+dy)+c)/(1.-a), Y+dy, gain=.85, offset=10.)


def predicted(coeff):
    return POLY@coeff[:2]+coeff[2]


class Optical(unittest.TestCase):
    def refused(self, result, reason=None):
        self.assertFalse(result["ok"])
        self.assertIsNone(result["coeff"])
        self.assertIsNone(result["holdout_coeff"])
        self.assertEqual(result["xy"].shape, (0, 2))
        if reason is not None:
            self.assertEqual(result["reason"], reason, result["stats"])
        json.dumps(result["stats"], allow_nan=False)

    def test_tilt_shear_and_common_offset(self):
        for a, b, c, dy in ((.052, -.037, 18.98, .22), (-.115, .066, 55.85, .48)):
            out = observe(LEFT, tilted(a, b, c, dy), POLY, 1.23)
            self.assertTrue(out["ok"], out["stats"])
            self.assertEqual(out["coeff"].shape, (3,))
            self.assertEqual(out["holdout_coeff"].shape, (4, 3))
            expected = predicted(np.array([a, b, c-1.23]))
            np.testing.assert_allclose(predicted(out["coeff"]), expected, atol=.008)
            for k, block in enumerate(out["holdout_coeff"]):
                np.testing.assert_allclose(predicted(block), expected, atol=.015)
                self.assertGreaterEqual(out["stats"][f"block{k}_n"], 2)
                self.assertGreaterEqual(out["stats"][f"block{k}_train"], 7)
            xy = out["xy"]
            self.assertTrue(np.issubdtype(xy.dtype, np.integer))
            self.assertEqual(len(xy), out["stats"]["inliers"])
            dist = np.abs(xy[:, None]-xy[None, :]).max(axis=-1)
            self.assertGreaterEqual(dist[~np.eye(len(xy), dtype=bool)].min(), 11)
            json.dumps(out["stats"], allow_nan=False)
            shifted = observe(LEFT, tilted(a, b, c+.20, dy), POLY, 1.23)
            self.assertTrue(shifted["ok"], shifted["stats"])
            np.testing.assert_allclose(predicted(shifted["coeff"])-predicted(out["coeff"]),
                                       .20, atol=.008)

    def test_phase_and_nominal_offset_do_not_select_support(self):
        mask = cv2.fillPoly(np.zeros_like(LEFT), [POLY], 255)
        mask.flags.writeable = False
        for shift in (18.15, 18.60):
            right = tilted(0., 0., shift, 0.)
            right.flags.writeable = False
            a = observe(LEFT, right, mask, 0.)
            b = observe(LEFT, right, mask > 0, 43.)
            self.assertTrue(a["ok"] and b["ok"])
            np.testing.assert_allclose(predicted(a["coeff"]), shift, atol=.005)
            np.testing.assert_array_equal(a["xy"], b["xy"])
            self.assertEqual(a["stats"], b["stats"])
            np.testing.assert_allclose(a["coeff"]-b["coeff"], [0., 0., 43.])
            np.testing.assert_allclose(a["holdout_coeff"]-b["holdout_coeff"],
                                       np.tile([0., 0., 43.], (4, 1)))

    def test_flat_and_periodic(self):
        flat = np.full_like(LEFT, 90)
        self.refused(observe(flat, flat, POLY, 0.), "insufficient_texture")
        tile = np.random.default_rng(42).integers(0, 255, (len(Y), 16), dtype=np.uint8)
        xx = np.arange(X.shape[1])
        repeated = observe(tile[:, xx%16], tile[:, (xx+21)%16], POLY, 0.)
        self.refused(repeated, "ambiguous_print")
        self.assertGreater(repeated["stats"]["forward_ambiguous"], 12)

    def test_reverse_competitor_outside_left_region(self):
        left = LEFT.copy()
        left[:, 174:232] = left[:, 110:168]
        inside = [[110, 4], [167, 4], [167, 150], [110, 150]]
        out = observe(left, ink(X+20, Y), inside, 0.)
        self.refused(out, "ambiguous_print")
        self.assertGreater(out["stats"]["reverse_ambiguous"], 12)
        self.assertEqual(out["stats"].get("forward_ambiguous", 0), 0)

    def test_wrong_correspondence_vertical_and_range(self):
        self.refused(observe(LEFT, ink(X+20, Y, seed=42), POLY, 0.))
        self.refused(observe(LEFT, ink(X+20, Y+2.5), POLY, 0.), "insufficient_alignment")
        self.refused(observe(LEFT, ink(X+20, Y), POLY, 0., search=(40, 55)))

    def test_unique_but_inconsistent_quadrant(self):
        right = ink(X+20, Y)
        right[:78, 145:] = ink(X+22, Y)[:78, 145:]
        out = observe(LEFT, right, POLY, 0.)
        self.refused(out, "held_block_disagreement")
        self.assertGreater(out["stats"]["aligned"], 30)
        self.assertGreater(out["stats"]["held_p90_px"], .9)

    def test_localized_texture_cannot_certify_rest_of_mask(self):
        left = np.zeros_like(LEFT)
        right = left.copy()
        left[30:80, 115:190] = LEFT[30:80, 115:190]
        right[30:80, 95:170] = LEFT[30:80, 115:190]
        self.refused(observe(left, right, POLY, 0.), "missing_block")

    def test_group_checks_both_halves_without_double_counting(self):
        right = ink(X+20, Y)
        one = observe(LEFT, right, POLY, 0.)
        group = observe([LEFT, LEFT], [right, right], POLY, 0.)
        self.assertTrue(one["ok"] and group["ok"])
        np.testing.assert_array_equal(group["xy"], one["xy"])
        np.testing.assert_array_equal(group["coeff"], one["coeff"])
        self.assertEqual(group["stats"]["half_p90_px"], 0.)
        self.refused(observe([LEFT, LEFT], [right, ink(X+20.4, Y)], POLY, 0.),
                     "temporal_disagreement")
        self.refused(observe([LEFT, LEFT], [right, np.zeros_like(right)], POLY, 0.),
                     "half_rejected")

    def test_invalid_inputs(self):
        self.refused(observe(LEFT, LEFT[1:], POLY, 0.), "invalid_images")
        self.refused(observe(LEFT, LEFT, [[0, 1], [1, 2]], 0.), "invalid_region")
        self.refused(observe(LEFT, LEFT, POLY, float("nan")), "invalid_d_cx")
        self.refused(observe(LEFT, LEFT, POLY, 0., (0, 96)), "invalid_search")


if __name__ == "__main__":
    unittest.main(verbosity=2)
