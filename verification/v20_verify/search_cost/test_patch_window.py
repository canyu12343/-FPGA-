"""Pure synthetic VGA masks. No reader, solver or private inputs."""
import unittest

from patch_window import SHAPE, candidate, cases, cv2, np, raster, reference, verify, window


class WindowTests(unittest.TestCase):
    def test_masks_and_clipping(self):
        rng = np.random.default_rng(73)
        stable = rng.random(SHAPE) < .45
        # Include true boundaries, empty/full fields, half-Q5 ties, and
        # 1- through 8-pixel strips around the support cutoff.
        masks = [raster(q) for _, q in cases()]
        for w in range(9):
            patch = np.zeros(SHAPE, "u1")
            patch[105:240, 50:50+w] = 1
            masks.append(patch)
        for x, y in ((0,0), (639,0), (0,479), (639,479)):
            masks.append(raster(np.array([[x-32,y-64], [x+32,y-64], [x+32,y+64],
                                          [x-32,y+64]], float) + .5/32))
        for patch in masks:
            patch.flags.writeable = False
            for selected in (stable, np.zeros(SHAPE, bool), np.ones(SHAPE, bool)):
                selected.flags.writeable = False
                verify(patch, selected)

    def test_rotated_and_strided_support(self):
        rng = np.random.default_rng(901)
        for _ in range(48):
            center = tuple(rng.uniform((-50, -50), (690, 530)))
            size = tuple(rng.uniform((1, 1), (600, 360)))
            q = cv2.boxPoints((center, size, float(rng.uniform(-90,90))))
            stable = rng.integers(0, 2, (480,1280), dtype="u1")[:, ::2].view(bool)
            verify(raster(q.astype(float)), stable)

    def test_probe_count_boundary(self):
        patch = np.zeros(SHAPE, "u1")
        patch[31:80, 90:182] = 1
        for n in (0, 1, 11, 12, 599, 600, 601):
            selected = np.zeros(SHAPE, bool)
            selected[45:60, 110:160].flat[:n] = True
            verify(patch, selected)
            self.assertEqual(len(candidate(patch, selected)[0]), n)

    def test_halo_is_required(self):
        patch = np.zeros(SHAPE, "u1")
        patch[50:100, 0:55] = 1
        stable = np.ones(SHAPE, bool)
        self.assertEqual(window(patch), np.s_[49:101, 0:64])
        proper = reference(patch, stable)
        tight = reference(patch[50:100, :55], stable[50:100, :55])
        self.assertGreater(len(tight[0]), len(proper[0]))
        verify(patch, stable)

    def test_alignment_includes_existing_zeroes(self):
        stable = np.ones(SHAPE, bool)
        for x, w in ((0,1), (0,64), (62,1), (63,2), (64,63), (65,62), (65,63), (576,64),
                     (639,1), (0,640)):
            patch = np.zeros(SHAPE, "u1")
            patch[:8, x:x+w] = 1
            rows, cols = window(patch)
            self.assertEqual(rows, slice(0,9))
            self.assertEqual((cols.start%64, cols.stop%64), (0,0))
            self.assertLessEqual(cols.start, max(x-1,0))
            self.assertGreaterEqual(cols.stop, min(x+w+1,640))
            verify(patch, stable)


if __name__ == "__main__":
    unittest.main()
