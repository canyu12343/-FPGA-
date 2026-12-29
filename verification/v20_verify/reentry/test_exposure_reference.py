"""A light reference cannot bridge a move, crop or near-hull obstruction."""
from types import SimpleNamespace
from unittest import TestCase, main
from unittest.mock import patch
import zlib

from test_local_live import np
from test_auto_v19 import grid
from test_light_motion_guard import box
from udp_contest_v9 import DTYPE
from geometry_v11.quality.scoped_motion import Rays
from geometry_v11.v19 import tracked_kernel
from geometry_v11.v20.reentry import exposure_reference as ref
from geometry_v11.v20.reentry.line_light import Guard


def image(left=0, right=0, blob=None):
    f = np.zeros((480, 640), dtype=DTYPE)
    for eye, level in (("raw_left", left), ("raw_right", right)):
        f[eye][:] = 100
        f[eye][160:218] += np.uint8(level)
    if blob is not None:
        eye, x, y = blob
        f[eye][y:y+22, x:x+22] = 206
    f.flags.writeable = False
    return f


class Reference(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rays = Rays(grid())
        cls.pack = tuple(image(a, b) for a, b in (
            (2, 2), (1, 4), (5, 2), (4, 1), (0, 4), (2, 2), (2, 0), (6, 6)))

    def setUp(self):
        self.zones = SimpleNamespace(excluded=np.zeros((480, 640), bool))
        self.zones.excluded[390:400, 57:65] = True
        self.shape = box()

    def base(self, packed=True):
        return Guard(self.pack[-1], self.rays, self.shape, self.zones, packed=packed)

    def choose(self, original, pack):
        return ref.select(original, pack, self.rays, self.shape, self.zones)

    def native(self):
        if tracked_kernel.library() is None:
            self.skipTest("packed motion kernel not installed")
        return self.base()

    def test_preparation_is_one_shot_on_original_eyes(self):
        old = self.native()
        trial = ref.Prepared(self.pack)
        # Same endpoint, different earlier frame. Raw identity must still win.
        swapped = self.pack[1:7] + (self.pack[0], self.pack[-1])
        with self.assertRaisesRegex(ValueError, "different_light_burst"):
            ref.select(old, swapped, self.rays, self.shape, self.zones, prepared=trial)
        a, why = self.choose(old, self.pack)
        b, why2 = ref.select(old, self.pack, self.rays, self.shape, self.zones, prepared=trial)
        self.assertEqual(why, why2)
        np.testing.assert_array_equal(a.packed.baseline, b.packed.baseline)
        np.testing.assert_array_equal(a.fixed, b.fixed)
        with self.assertRaisesRegex(ValueError, "different_light_burst"):
            ref.select(old, self.pack, self.rays, self.shape, self.zones, prepared=trial)

    def test_per_eye_exact_sums_and_round_to_even(self):
        left = [0, 2, 4, 6, 7, 99, 5000, 9180]
        right = [9180, 2, 4, 700, 14, 7, 1, 8]
        words = [np.full(tracked_kernel.SMALL, (b << 16) | a, np.uint32)
                 for a, b in zip(left, right)]
        self.assertTrue((ref.block_medians(words) == (8 << 16 | 6)).all())
        self.assertTrue((ref.block_medians(words[::-1]) == (8 << 16 | 6)).all())
        with self.assertRaisesRegex(ValueError, "reference_burst"):
            ref.block_medians(words[:-1])
        words[-1][0, 0] = 9181 << 16
        with self.assertRaisesRegex(ValueError, "reference_range"):
            ref.block_medians(words)

    def test_unpacked_preserves_endpoint_and_wrong_anchor_rejected(self):
        old = self.base(packed=False)
        self.assertEqual(self.choose(old, self.pack), (old, "unchanged"))
        if tracked_kernel.library() is not None:
            with self.assertRaisesRegex(ValueError, "reference_endpoint"):
                self.choose(self.base(), self.pack[::-1])

    def test_fresh_obstruction_each_eye_and_mixed_lighting(self):
        old = self.native()
        stamps = [zlib.crc32(f) for f in self.pack]
        baseline = old.packed.baseline.copy()
        chosen, why = self.choose(old, self.pack)
        self.assertEqual(why, "block_median")
        self.assertTrue(np.array_equal(chosen.packed.baseline, tracked_kernel.Threshold(image(2, 2)).baseline))
        self.assertFalse(chosen.packed.baseline.flags.writeable)
        self.assertTrue(np.array_equal(baseline, old.packed.baseline))
        self.assertTrue(np.all(chosen.fixed >= old.fixed))
        self.assertEqual(stamps, [zlib.crc32(f) for f in self.pack])
        for eye in ("raw_left", "raw_right"):
            for intensity in (0, 12):
                with self.subTest(eye=eye, level=intensity):
                    with self.assertRaisesRegex(ValueError, "motion_at_object|broad_motion"):
                        chosen.before(image(intensity, intensity, (eye, 310, 190)))

    def test_interval_conflict_and_extra_margin(self):
        old = self.native()
        for index in (0, 4, 7):
            seq = list(self.pack)
            seq[index] = image(blob=("raw_left", 295, 210))
            endpoint = Guard(seq[-1], self.rays, self.shape, self.zones)
            self.assertEqual(self.choose(endpoint, seq), (endpoint, "incompatible"))
        seq = list(self.pack)
        seq[2] = image(blob=("raw_left", 54, 65))
        candidate, why = self.choose(old, seq)
        self.assertEqual(why, "block_median")
        self.assertTrue(np.all(candidate.fixed >= old.fixed))
        self.assertGreater(candidate.fixed.sum(), old.fixed.sum())

    def test_kernel_error_must_surface(self):
        old = self.native()
        with patch.object(Guard, "before", side_effect=ValueError("motion_inputs")):
            with self.assertRaisesRegex(ValueError, "motion_inputs"):
                self.choose(old, self.pack)


if __name__ == "__main__":
    main()
