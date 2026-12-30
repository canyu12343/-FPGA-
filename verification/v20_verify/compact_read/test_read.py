"""Run directly in a disposable process. This never changes the parent shell's affinity."""
from contextlib import ExitStack
from dataclasses import replace
from io import BytesIO
import unittest
from zlib import crc32

if __name__ == "__main__":
    from limits import check, restrict
    restrict()
    from live_codec import BLOCK, Codec, sha
    from spool import COUNT, Lane, image, one_pass, pair, zstd


@unittest.skipUnless(__name__ == "__main__", "run test_read.py in its own bounded process")
class TestRead(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.codec = Codec()
        stack = ExitStack()
        cls.addClassCleanup(stack.close)
        cls.rows, cls.files = stack.enter_context(pair(cls.codec, count=2))

    def tearDown(self):
        check()

    def block(self, packed):
        stream = self.files[0 if packed else 1]
        stream.seek(0)
        return stream.read(self.rows[0].packed_size if packed else BLOCK)

    def invalid(self, data, packed, why, **changes):
        row = replace(self.rows[0], **changes)
        lane = Lane(self.codec, (row,), BytesIO(data), packed)
        with self.assertRaisesRegex(ValueError, why):
            lane.take(row)
        with self.assertRaisesRegex(ValueError, "closed_pass"):
            lane.take(row)

    def test_parity_both_orders(self):
        for reverse in (0, 1):
            result = one_pass(self.codec, self.rows, self.files, reverse)
            self.assertEqual([r["seq"] for r in result], [1, 2])
            self.assertEqual(result[0]["first"], "plain" if reverse else "packed")
            for sample in result:
                for key in ("plain", "packed"):
                    stamp = sample[key]
                    self.assertEqual(stamp["wall"], sum(v for k, v in stamp.items()
                                                       if k not in ("cycles", "wall")))
                self.assertEqual(sample["plain"]["inflate"], 0)
                self.assertEqual(sample["plain"]["packed_sha"], 0)

    def test_no_truncation_extra_or_wrong_item(self):
        for packed in (False, True):
            data = self.block(packed)
            self.invalid(data[:-1], packed, "short_spool")
            lane = Lane(self.codec, self.rows[:1], BytesIO(data + b"!"), packed)
            lane.take(self.rows[0])
            with self.assertRaisesRegex(ValueError, "trailing"):
                lane.finish()
            lane = Lane(self.codec, self.rows, BytesIO(data), packed)
            with self.assertRaisesRegex(ValueError, "unexpected_exposure"):
                lane.take(self.rows[1])
            lane = Lane(self.codec, self.rows, BytesIO(data), packed)
            lane.take(self.rows[0])
            with self.assertRaisesRegex(ValueError, "unexpected_exposure"):
                lane.take(self.rows[0])

    def test_payload_reordered_under_valid_header(self):
        for packed in (False, True):
            stream = self.files[0 if packed else 1]
            stream.seek(self.rows[0].packed_size if packed else BLOCK)
            moved = stream.read(self.rows[1].packed_size if packed else BLOCK)
            self.invalid(moved, packed, "changed_packed_spool" if packed else "changed_live_crc",
                         packed_size=len(moved))

    def test_crc_sha_and_terminal_counts(self):
        row = self.rows[0]
        for packed in (False, True):
            data = self.block(packed)
            damaged = data[:-1] + bytes([data[-1] ^ 1])
            self.invalid(damaged, packed, "changed_packed_spool" if packed else "changed_live_crc")
            self.invalid(data, packed, "changed_live_crc", live_crc=row.live_crc ^ 1)
            self.invalid(data, packed, "changed_live_sha", live_sha=bytes(32))
            self.invalid(data, packed, "bad_live_or_count", invalid=row.invalid + 1)
            self.invalid(data, packed, "bad_live_or_count", excluded=row.excluded + 1)

    def test_bad_checksum_even_with_rebound_spool_hash(self):
        data = self.block(True)
        damaged = data[:-1] + bytes([data[-1] ^ 1])
        row = replace(self.rows[0], packed_sha=sha(damaged))
        with self.assertRaises(zstd.ZstdError):
            Lane(self.codec, (row,), BytesIO(damaged), True).take(row)

    def test_illegal_code_even_with_rebound_live_hashes(self):
        data = b"\x01\x18" + self.block(False)[2:]  # code 6145
        self.invalid(data, False, "bad_live_or_count", live_crc=crc32(data), live_sha=sha(data))

    def test_native_integrity_and_limits(self):
        f = image(1).tobytes()
        with self.assertRaisesRegex(ValueError, "bad_native"):
            self.codec.audit(f, sha(f), crc32(f) ^ 1)
        with self.assertRaisesRegex(ValueError, "excessive_rows"):
            with pair(self.codec, COUNT + 1):
                self.fail("unbounded_spool")


if __name__ == "__main__":
    unittest.main()
