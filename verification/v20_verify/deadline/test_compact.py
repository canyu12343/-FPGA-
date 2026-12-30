"""Compact source integrity and LIVE/held separation with one artificial frame."""

from hashlib import sha256
from io import BytesIO
from types import SimpleNamespace as NS
from unittest import TestCase, main
from zlib import crc32
from test_project import source
import overlap
import compact_channel as c


class TestProjection(TestCase):
    def setUp(self):
        data = source()
        self.live = bytes(c.mr.codec.live(data))
        self.item = c.bridge.Exposure(
            1, crc32(data), crc32(self.live), sha256(data).digest()
        )
        self.zipped = c.zstd.ZstdCompressor(level=1).compress(self.live)
        self.c = c.Channel.__new__(c.Channel)
        self.c.fn = c.native.connect().osh4_restore
        self.c.rows = [
            c.Receipt(
                self.item,
                *c.slot_project.convert(data.tobytes())[4:],
                len(self.zipped),
                sha256(self.live).digest(),
                sha256(self.zipped).digest()
            )
        ]
        self.c.index = 0
        self.c.prefix = NS()
        self.c.storage = BytesIO(self.zipped)
        self.c.z = c.zstd.ZstdDecompressor(max_window_size=8192)

    def test_live(self):
        [(start, item, data)] = list(self.c.stream(self.c.prefix))
        frame, still = self.c(item, data, False, start)
        self.assertIsNone(still)
        self.assertFalse(frame.full)
        import numpy as np

        for actual, reference in zip(
            (frame.q, frame.conf, frame.trusted, frame.preview),
            c.wire.unpack(self.live, False)[:4],
        ):
            self.assertTrue(np.array_equal(actual, reference))
        with self.assertRaises(ValueError):
            self.c(item, data, False, start)

    def test_unsolicited_still(self):
        self.c.history = NS(offset=lambda seq: -1)
        with self.assertRaisesRegex(ValueError, "unrequested"):
            self.c.still(NS(seq=1), self.item, self.live)
        with self.assertRaisesRegex(ValueError, "unexpected"):
            self.c(self.item, self.live, True, 0.0)

    def test_corruption(self):
        self.c.storage = BytesIO(self.zipped[:-1])
        with self.assertRaisesRegex(ValueError, "changed_spool"):
            list(self.c.stream(self.c.prefix))
        with self.assertRaisesRegex(ValueError, "changed_live"):
            self.c(self.item, self.live[:-1], False, 0.0)
        with self.assertRaisesRegex(ValueError, "bad_live_or_count"):
            c.decode_counts(self.live, 0, 0, self.c.fn)

    def test_extra_byte(self):
        self.c.storage = BytesIO(self.zipped + b"A")
        with self.assertRaisesRegex(ValueError, "trailing_spool"):
            list(self.c.stream(self.c.prefix))


if __name__ == "__main__":
    main()
