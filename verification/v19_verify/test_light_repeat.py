"""Eight-frame diagnostics must never bridge epochs, gaps or synthetic duplicates."""
from types import SimpleNamespace
import unittest

import exercise_chain as chain
from light_repeat import np, Tap, compare_halves, summary


class Windows(unittest.TestCase):
    def test_breaks(self):
        tap = Tap()
        tap.view = SimpleNamespace(epoch=(1, 0))
        tap.arm()
        def submit(i, gen):
            f = dict(generation=gen, frame_id=i & 0xffffffff)
            tap(f)
            self.assertNotIn("rx_epoch", f)
        submit(0, 1)
        submit(2, 1)               # missing ID
        submit(3, 2)               # decoder epoch
        tap.view.epoch = (2, 1)
        submit(4, 2)               # relay epoch
        for i in range(-3, 6):     # unsigned wrap; the ninth is not armed
            submit(i, 2)
        self.assertEqual(tap.breaks, 4)
        self.assertEqual([f["frame_id"] for f in tap.take()], [i & 0xffffffff for i in range(-3, 5)])
        with self.assertRaises(ValueError):
            tap.take()
        tap.arm()
        self.assertFalse(tap.ready.is_set())

    def test_average(self):
        y = np.array([0,255,0,255,255,0,255,0], "u1").reshape(8,1,1)
        self.assertEqual(compare_halves(y), (127.5,255.,0.))
        self.assertEqual(compare_halves(np.zeros((8,4,1),"u1")), (0.,0.,0.))

    def test_moving(self):
        e = chain.Fixture(chain.rays.Scene(), "OSR2")
        tap = Tap()
        tap.view = e.view
        e.view.on_frame = tap
        tap.arm()
        for i in range(1,9):
            e.send(e.make(i, "place" if i<=4 else "away"))
        frames = tap.take()
        result = summary(frames, e.geom)
        self.assertFalse(result["stationary"])
        self.assertFalse(any("gap_px" in k for k in result))
        self.assertLessEqual(result["axial_common_pct"],result["native_common_pct"])
        self.assertLessEqual(result["native_common_pct"],result["native_sample_pct"])
        for changed, reason in (({"crc32":frames[0]["crc32"]},"repeated_frame"),
                                ({"frame_id":99},"discontinuity"),
                                ({"raw_right":frames[0]["raw_right"]},"repeated_eye"),
                                ({"raw":b"bad"},"payload"),
                                ({"certificate":dict(frames[-1]["certificate"],skew_lines=2.)},"skew")):
            with self.assertRaisesRegex(ValueError, reason):
                summary(frames[:-1]+[dict(frames[-1],**changed)], e.geom)


if __name__ == "__main__":
    unittest.main()
