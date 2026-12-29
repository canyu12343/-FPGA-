"""Tiny synthetic OSH4 fields. Never call load() or open movie data."""
from hashlib import sha256
from io import BytesIO
import unittest
from unittest.mock import patch
from zlib import crc32

if __package__:
    from . import window
else:
    import window
from compact import reference
from geometry_v11.v20 import wire
import numpy as np


class Window(unittest.TestCase):
    def test_one_based_arrival_and_zero_based_slot(self):
        event = dict(first=39, issued=35, last=49, seal=129)
        address = window._positions(range(39, 47), event)
        self.assertEqual(address, tuple([(3, j) for j in range(5, 11)]
                                        + [(4, j) for j in range(5)]))
        for bad in (range(38, 46), range(40, 48), range(39, 46)):
            with self.assertRaises(ValueError):
                window._positions(bad, event)
        with self.assertRaises(ValueError):
            window._positions(range(39, 47), dict(event, last=50))

    def test_last_partial_strip_mask_immutability_and_tampering(self):
        f = np.zeros((11, 17, 6), wire.DTYPE)
        f["disp_q"] = np.arange(44, 55)[:, None, None]
        f["disp_q"][:, -1, -1] = 65535
        f["conf"] = 255
        f["left"] = 91
        raw = f.tobytes()
        proof = dict(files={"stream.bin": sha256(raw).hexdigest()},
                     native_crc=[crc32(a) for a in f],
                     live_crc=[crc32(reference.live(a)) for a in f])
        def run(body=raw, expected=proof):
            with patch.multiple(wire, HEIGHT=17, WIDTH=6):
                return window._tail(BytesIO(body), expected, wire, reference.live, np)
        held = run()
        self.assertEqual([a["disp_q"][0, 0] for a in held], [46, 47, 48])
        for frame in held:
            self.assertEqual(set(frame), {"disp_q", "conf"})
            self.assertEqual(frame["disp_q"][-1, -1], 65535)
            self.assertTrue((frame["conf"] == 0x92).all())
            with self.assertRaises(TypeError):
                frame["left"] = None
            for plane in frame.values():
                with self.assertRaises(ValueError):
                    plane.flags.writeable = True
        for k in ("live_crc", "native_crc"):
            bad = proof[k].copy()
            bad[2] ^= 1
            with self.assertRaisesRegex(ValueError, "wrong_exposure"):
                run(expected={**proof, k: bad})
        for bad in (raw[:-1], raw+b"x", b"x"+raw[1:], f[::-1].tobytes()):
            with self.assertRaises(ValueError):
                run(bad)


if __name__ == "__main__":
    unittest.main()
