"""Analytic anchor controls. No developer data, calibration or board."""
import unittest

import dev_roll as d
from shape_anchor import ceiling, corridor, orthogonal

np = d.np


def render(spans, midpoint):
    cam_b = 32.
    center = np.array(midpoint)+[cam_b/2., 0., 0.]
    basis = np.array([[0., -1., 0.], [0., 0., 1.], [1., 0., 0.]])
    index = np.array([[bool(i & k) for k in (1, 2, 4)] for i in range(8)], float)
    corners = ((index-.5)*np.array(spans)[[2, 1, 0]])@basis+center
    left = corners[:, :2]/corners[:, 2, None]*[611., 619.]+[321., 239.]
    right = left.copy()
    right[:, 0] -= cam_b*611./corners[:, 2]+.375
    return dict(corners=corners, left=left, right=right, dims=spans,
                volume_cm3=float(np.prod(spans)*.001), rig_range_mm=np.linalg.norm(midpoint))


class Anchor(unittest.TestCase):
    def test_left_offset_and_permuted_legs(self):
        shape = [221., 152., 136.]
        middle = [-23., 83., 940.]
        spans, center = orthogonal(render(shape, middle))
        np.testing.assert_allclose(spans, shape)
        np.testing.assert_allclose(center, [-23., 940., -83.], atol=1.e-8)

    def test_change_one_height_only(self):
        midpoint = [7., 80., 870.]
        geometry = render([210., 130., 100.], midpoint)
        target = [210., 130., 120., 3276., np.linalg.norm([7., 70., 870.])]
        flags = ceiling(geometry, target, .1)
        self.assertTrue(flags["height_only"] and flags["any_single_extent"] and flags["fixed_anchor_upper"])
        self.assertFalse(flags["long_only"] or flags["short_only"])

    def test_radial_contradiction(self):
        geometry = render([210., 130., 100.], [7., 80., 870.])
        target = [210., 130., 100., 2730., 1000.]
        self.assertFalse(any(ceiling(geometry, target, 1.).values()))

    def test_strict_and_sign_crossing(self):
        a = np.array([1., -2., 0.])
        changes = np.array([[-2., 4., 0.], [1., 0., 0.]])
        self.assertTrue(corridor(a, changes, [.1, 1.]))
        self.assertFalse(corridor(a, np.zeros((2, 3)), [np.sqrt(5.), 3.]))


if __name__ == "__main__":
    unittest.main()
