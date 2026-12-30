"""Analytic self-tests. No calibration archive is imported by this driver."""
import unittest
from limits import start, room
if __name__ == "__main__":
    start()

from disparity import camera, cv2, evaluate, grid, inverse, np, raster, slope


def model(scale=1.):
    k = np.array([[510., 0., 320.], [0., 510., 240.], [0., 0., 1.]])
    right = k.copy()
    right[0, 2] += 1.25
    baseline = 32.*scale
    return camera(dict(K1=k, K2=right, D1=np.zeros(5), D2=np.zeros(5), size=(640, 480),
                       R1=np.eye(3), R2=np.eye(3), R=np.eye(3), T=[-baseline, 0., 0.],
                       baseline_mm=baseline, P1=np.c_[k, np.zeros(3)],
                       P2=np.c_[right, [-510.*baseline, 0., 0.]]))


def observation(c):
    board = np.c_[np.mgrid[:9, :6].T.reshape(-1, 2).astype(float)*18., np.zeros(54)]
    xyz = board @ cv2.Rodrigues(np.array([.18, -.25, .12]))[0].T + [-60., -55., 730.]
    pair = np.stack([cv2.projectPoints(x, np.zeros(3), np.zeros(3), c[k], None)[0].reshape(54, 2)
                     for x, k in ((xyz, "K1"), (xyz+c["T"], "K2"))])
    return board, pair


class Check(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.c = model()
        cls.board, cls.pair = observation(cls.c)
        cls.nodes = grid(cls.c)

    def test_nominal_with_principal_difference(self):
        row = evaluate(self.board, self.pair, self.c, self.nodes)
        np.testing.assert_allclose(row["error"], 0., atol=1.e-7)
        self.assertTrue(row["q4_mask"].all())

    def test_right_cannot_move_reference(self):
        moved = self.pair.copy()
        moved[1] += [.2, -.15]
        a = evaluate(self.board, self.pair, self.c, self.nodes)
        b = evaluate(self.board, moved, self.c, self.nodes)
        np.testing.assert_array_equal(a["expected"], b["expected"])
        np.testing.assert_allclose(b["error"][..., 0], -.2, atol=1.e-7)
        np.testing.assert_allclose(b["error"][..., 1], .15, atol=1.e-7)

    def test_unobservable_length_unit(self):
        a = evaluate(self.board, self.pair, self.c, self.nodes)
        b = evaluate(self.board*1.12, self.pair, model(1.12), self.nodes)
        np.testing.assert_allclose(b["z"], 1.12*a["z"], atol=1.e-5)
        np.testing.assert_allclose(a["error"], b["error"], atol=1.e-7)

    def test_address_rounds_before_fractional_interpolation(self):
        nodes = self.nodes[:, :, :2].copy()
        nodes[0, 1, 0] += 1
        uv = np.array([[7.5, 0.], [8., 0.]])
        q = raster(nodes, uv)
        np.testing.assert_allclose(q, [[7.53125, 0.], [8.0625, 0.]])
        back, ok = inverse(nodes, q, q)
        self.assertTrue(ok.all())
        np.testing.assert_allclose(back, uv, atol=1.e-7)

    def test_outside_grid_not_clamped(self):
        xy = np.array([[-1., 14.], [5., 479.], [78., 94.]])
        _, ok = inverse(self.nodes[:, :, :2], xy, xy)
        self.assertEqual(ok.tolist(), [False, False, True])

    def test_slope_and_degenerate_support(self):
        d = np.linspace(14., 32., 12)
        loc = np.column_stack((np.sin(d), np.cos(d)))
        y = -.13 + .017*d + loc[:, 1]*.04
        out = slope(d, y, loc)
        np.testing.assert_allclose([out["pct"], *out["delete_one_pct"]], 1.7, atol=1.e-9)
        self.assertEqual(slope(d*.01 + 30., y)["status"], "narrow_depth")
        self.assertEqual(slope(d, y, np.c_[d, loc[:, 1]])["status"], "depth_confounded")

    def test_eyes_must_not_be_interchanged(self):
        with self.assertRaisesRegex(ValueError, "bad_correspondence"):
            evaluate(self.board, self.pair[::-1], self.c, self.nodes)


if __name__ == "__main__":
    status = unittest.main(exit=False).result
    print(room())
    raise SystemExit(not status.wasSuccessful())
