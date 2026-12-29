"""A split on the decimated image must be proved on this exposure alone."""
import unittest
import zlib

import test_selector as fixture
from geometry_v11.v20.auto_pose import Selector, WAIT
from geometry_v11.v20.auto_pose.timeline import Timeline

np = fixture.np


def split(i, *, blank=False, cut=False, step=False, moved=False, phase=False,
          third=False, single=False, wire=False, unverified=False, end=False):
    image, code, conf, _ = fixture.picture(i, blank=blank)
    image, code, conf = (a.copy() for a in (image, code, conf))
    # Drop one whole column only at the original 8-pixel sample centres.
    conf[4::8, 596] = 0
    if cut:
        # Two separate adjacent objects with a true invalid strip.
        conf[250:450, 592:603] = 0
    if single:
        # A one-point bridge in the primary finer lattice is insufficient.
        conf[250:450, 596:600] = 0
        conf[336, 596] = 130
    if wire:
        conf[250:450, 596:600] = 0
        conf[336:339, 596:600] = 130
    if phase:
        # One independently sampled lattice has no connection.
        conf[250:450:2, 598] = 0
    if step:
        code[250:450, 597:712] += 2*64
    if moved:
        wall = image[250:450, 597:712]
        wall[:] = np.roll(wall, 7, axis=0)
    if unverified:
        # One of the four independent Q6 votes has disappeared everywhere.
        conf[2::8, 2::8] = 0
    if end:
        # Native subpixel-aligned one-column cut through one whole half.
        conf[250:356, 597] = 0
    if third:
        conf[4::8, 548] = 0
    for a in image, code, conf:
        a.flags.writeable = False
    return image, code, conf, zlib.crc32(code, zlib.crc32(conf))


class Split(unittest.TestCase):
    def held(self):
        t = Timeline(fixture.CAM)
        for i in range(1, WAIT+1):
            t.feed(i, *fixture.picture(i))
        self.assertEqual(t.latest, 1)
        return t

    def test_two_sections_support_a_current_split(self):
        t = self.held()
        x = split(WAIT+1)
        self.assertIsNone(t.selector.plane.locate(x[1], x[2], x[0]))
        self.assertEqual(t.feed(WAIT+1, *x), (WAIT+1, "held", 1))
        self.assertEqual(t.selector.split_verified, 1)
        self.assertEqual(t.selector.requests, [WAIT])

    def test_cannot_build_an_initial_box_or_reacquire(self):
        s = Selector(fixture.CAM)
        for i in range(1, WAIT+4):
            self.assertEqual(s.feed(i, *split(i)).status, "no_target")
        self.assertEqual(s.requests, [])
        t = self.held()
        self.assertEqual(t.feed(WAIT+1, *split(WAIT+1, cut=True))[-1], 0)
        self.assertEqual(t.feed(WAIT+2, *split(WAIT+2))[-1], 0)
        self.assertEqual(t.selector.split_verified, 0)
        self.assertEqual(t.snapshot()["events"][0]["retired"], WAIT+1)

    def test_disconnect_change_occlusion_or_third_body_withdraws(self):
        for case in ("cut", "step", "moved", "third", "single", "wire", "unverified", "end"):
            with self.subTest(case=case):
                t = self.held()
                data = split(WAIT+1, **{case: True})
                result = t.feed(WAIT+1, *data)
                self.assertEqual(result[2], 0)
                self.assertEqual(t.selector.split_verified, 0)

    def test_alternating_native_holes_do_not_remove_a_real_connection(self):
        # A second lattice can also be fragmented. Measured neighbouring
        # pixels between its rows still cover the two halves of the seam.
        t = self.held()
        self.assertEqual(t.feed(WAIT+1, *split(WAIT+1, phase=True))[-1], 1)
        self.assertEqual(t.selector.split_verified, 1)

    def test_sequence_gap_removes_join_rights(self):
        t = self.held()
        with self.assertRaisesRegex(ValueError, "frame_gap"):
            t.feed(WAIT+2, *split(WAIT+2))
        self.assertFalse(t.selector.open_generation)
        self.assertIsNone(t.selector.locked)


if __name__ == "__main__":
    unittest.main()
