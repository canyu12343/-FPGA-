"""One synthetic VGA burst per test, no stored exposures or calibration."""
from pathlib import Path
import site
import sys
import unittest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/"real_rim"), str(HERE.parents[2]/"software/host_pc")]
if __name__ == "__main__":
    import memory_guard
    memory_guard.LIMIT = 190*memory_guard.MiB
    memory_guard.restrict()
    if sys.flags.no_user_site:
        sys.path.append(site.getusersitepackages())

import cv2
import numpy as np
from udp_contest_v9 import DTYPE
from geometry_v11.quality import scoped_motion as sm
from geometry_v11.v20.reentry import isolation
import temporal_probe as probe


def box(dx=0):
    p = np.array([[250., 180.], [370., 180.], [370., 290.], [250., 290.]]*2)
    p[:, 0] += dx
    return dict(left=p, right=p-[20., 0.])


def burst(*, jump=False, jitter=False, weak=False, patch=None, band=False, replacement=False):
    frames = np.zeros((8, 480, 640), dtype=DTYPE)
    for i, f in enumerate(frames):
        offset = int(jump and i == 7)
        for eye, x in (("left", 250), ("right", 230)):
            x += offset
            f[eye] = 75
            level = 160 if replacement and i >= 4 else 192
            f[eye][180:291, x:x+121] = 77 if weak else level
            f["raw_"+eye] = f[eye]
            f["raw_"+eye][0, 0] += i
        if patch and not i:
            name, col = patch
            f[name][220:232, col:col+10] = 220
        if band and not i:
            f["raw_left"][70:82] += 12
        f["disp_q"] = 1280 + (48*((i//2)%2) if jitter else 0)
        f["conf"] = 194
        if jitter and i%2:
            f["conf"][::8, ::8] = 0
    frames.flags.writeable = False
    return frames


class Temporal(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Use the production four-tap gather with an in-memory identity map.
        rays = sm.Rays.__new__(sm.Rays)
        y, x = np.ogrid[:480, :640]
        valid = (x < 639) & (y < 479)
        index = np.where(valid, y*640+x, 0).astype("i4")
        rays.index = np.broadcast_to(index[..., None], (480, 640, 2))
        rays.usable = np.broadcast_to(valid[..., None], (480, 640, 2))
        cls.rays = rays

    def test_confidence_and_q6_alone_cannot_hit_raw_guard(self):
        row = probe.diagnose(burst(jitter=True), self.rays, box())
        self.assertTrue(row["binocular_observed"])
        self.assertAlmostEqual(row["common_shift_px"], 0.)
        self.assertGreater(row["jump_fraction"], .3)
        self.assertGreater(row["confidence_flip_fraction"], .15)
        self.assertEqual(row["first_contact"], "outside")
        self.assertTrue(all(type(v) in (int, float, bool, str) for v in row.values()))

    def test_endpoint_jump_with_unchanged_disparity(self):
        row = probe.diagnose(burst(jump=True), self.rays, box())
        self.assertEqual(row["first_contact"], "own_eye")
        self.assertGreater(row["raw_left_all_seven"], 0)
        self.assertAlmostEqual(row["left_last_step_px"], 1.)
        self.assertAlmostEqual(row["right_earlier_step_px"], 0.)
        self.assertAlmostEqual(row["common_shift_px"], 1.)
        self.assertAlmostEqual(row["eye_difference_px"], 0.)
        self.assertEqual(row["jump_fraction"], 0.)

    def test_unsupported_silhouette_is_unknown(self):
        row = probe.diagnose(burst(weak=True), self.rays, box())
        self.assertFalse(row["binocular_observed"])
        self.assertNotIn("common_shift_px", row)

    def test_same_outline_changed_surface_is_not_a_release(self):
        frames = burst(replacement=True)
        zones = sm.exclusions(frames, self.rays)
        with self.assertRaisesRegex(ValueError, "motion_at_object"):
            zones.disjoint(box())
        row = probe.diagnose(frames, self.rays, box(), zones=zones)
        self.assertEqual(row["first_contact"], "own_eye")
        self.assertAlmostEqual(row["common_shift_px"], 0.)
        self.assertEqual(row["jump_fraction"], 0.)

    def test_right_sweep_and_left_margin_match_raw_veto(self):
        for source, expected in ((("raw_right", 165), "sweep95"), (("raw_left", 410), "margin28")):
            with self.subTest(source=source):
                frames = burst(patch=source)
                zones = sm.exclusions(frames, self.rays)
                with self.assertRaisesRegex(ValueError, "motion_at_object"):
                    zones.disjoint(box())
                row = probe.diagnose(frames, self.rays, box(), zones=zones, filtered=False)
                self.assertEqual(row["zone_xor_px"], 0)
                self.assertEqual(row["first_contact"], expected)
                self.assertGreater(row["actual_guard_px"], 0)

    def test_row_light_and_wrong_zone_source(self):
        frames = burst(band=True)
        row = probe.diagnose(frames, self.rays, box())
        self.assertGreater(row["raw_left_original"], 0)
        self.assertEqual(row["raw_left_retained"], 0)
        wrong = np.zeros((480, 640), bool)
        wrong[230, 301] = True
        row = probe.diagnose(frames, self.rays, box(), zones=sm.Zones(1., 0., wrong))
        self.assertEqual(row["first_contact"], "zone_mismatch")

    def test_overlap_does_not_authorize_a_survivor(self):
        mask = np.zeros((480, 640), bool)
        mask[230, 442] = True
        zones = sm.Zones(2., .5, mask)
        both = [(box(), {}), (box(95), {})]
        for rows, reason in ((both, "overlapping_motion"), (both[1:], "motion_at_object")):
            with self.assertRaisesRegex(ValueError, reason):
                isolation.stationary_hits(rows, zones, {})
            self.assertEqual(probe.partition(rows, zones)["partition_veto"], reason)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    try:
        unittest.main()
    finally:
        print(memory_guard.peak())
