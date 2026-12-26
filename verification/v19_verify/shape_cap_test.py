"""Physics-only cap recovery and negative controls. No replay or collection access."""
import unittest

import dev_roll as d
import precision_scenes as synthetic
import shape_cap as cap

np = d.np


def test_setup(distance, yaw, pattern):
    """Known pose only for an artificial displacement unit test, never inference."""
    scene = synthetic.Scene(distance, pattern, yaw, "regular", 678951+distance+yaw)
    frames = tuple(synthetic.frames(scene))
    cam = synthetic.CAM
    _, _, _, center, axes = synthetic.placement(scene)
    basis = axes[[2, 0, 1]]
    real = cap.pg.Pose(center, basis, np.array(scene.dims)[[2, 0, 1]], cam)
    biased = cap.raise_top(real, -2.*distance/cam["fy"])
    return frames, real, biased


class Endpoint(unittest.TestCase):
    def test_injected_two_pixel_height_error(self):
        for depth, angle, contour in ((3000, 32, "print"), (2000, -32, "weak"), (3000, -32, "weak")):
            with self.subTest(depth=depth, angle=angle):
                frames, real, biased = test_setup(depth, angle, contour)
                result = cap.proposal(frames, biased, {})
                difference = (result.side[0]-real.side[0])*real.cam["fy"]/depth
                self.assertLessEqual(abs(difference), .25)
                np.testing.assert_allclose(result.points()[::2], real.points()[::2], atol=1.e-7)

    def test_missing_eye(self):
        frames, _, biased = test_setup(3000, 32, "print")
        samples = cap.sample(frames, biased)
        for _, pixels in samples[0][1]:
            pixels[:] = 70.
        with self.assertRaisesRegex(ValueError, "weak_endpoint_contrast"):
            cap.profile(samples, .8)

    def test_inconsistent_halves(self):
        frames, _, biased = test_setup(3000, 32, "print")
        samples = cap.sample(frames, biased)
        for eye in samples[0]:
            for _, pixels in eye:
                moved = pixels[1].reshape(13, 13)
                moved[2:] = moved[:-2].copy()
                moved[:2] = moved[2]
        with self.assertRaises(ValueError):
            cap.profile(samples, 1.2)

    def test_partition_of_unity(self):
        frames, _, biased = test_setup(3000, -32, "weak")
        for eye in cap.sample(frames, biased)[0]:
            for sections, _ in eye:
                masks = cap.occupancy(sections, .8)
                self.assertGreaterEqual(masks.min(), -1.e-8)
                np.testing.assert_allclose(masks.sum(-1), 1., atol=1.e-6)

    def test_temporal_common_and_signed(self):
        a = np.arange(16.)/64.
        fixed = cap.measure_components(a, a)
        self.assertEqual(fixed["temporal_px"], 0.)
        self.assertGreater(fixed["shared_px"], 0.)
        self.assertAlmostEqual(fixed["mean_bias_px"], float(np.median(a)))
        alternating = cap.measure_components(a, -a)
        self.assertEqual(alternating["shared_px"], 0.)
        self.assertAlmostEqual(alternating["persistent_floor_px"], 1./64.)
        self.assertAlmostEqual(alternating["temporal_px"], fixed["shared_px"])
        with self.assertRaisesRegex(ValueError, "unpaired_cells"):
            cap.measure_components(a[:3], a[:3])


if __name__ == "__main__":
    unittest.main()
