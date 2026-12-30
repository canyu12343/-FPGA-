"""In-memory protocol controls and an independent parity reference."""
from pathlib import Path
from random import Random
from struct import Struct
from zlib import crc32
import sys
import unittest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT/'software'/'host_pc'))
from geometry_v11.v20 import osr3_repair as fec

SEQ, CAL = 0xffffffff, 0x53494d35
HEADER = Struct('>4sIHHHHIHhIBBBB')
OWNER, FIRST, DUE = 18, 12300000000, 12325000000


def fixture(seq=SEQ):
    rng = Random(653)
    packets = []
    for i in range(1067):
        tail = i == 1066
        header = HEADER.pack(b'OSR3', seq, i, 1067, 640, 480, CAL, 99, -1,
                             0x8765abcd if tail else 0, 30+tail, 6, 9, 5)
        data = (rng.randbytes(64)+bytes(32)+rng.randbytes(864)+bytes(432)
                if tail else rng.randbytes(1392))
        packets.append(header+data)
    return packets


def independent(packets, ordinal):
    col = bytearray(1424)
    for p in packets[ordinal::16]:
        for i, v in enumerate(p):
            col[i] ^= v
    data = Struct('>4sIHH').pack(b'O3P1', int.from_bytes(packets[0][4:8], 'big'), ordinal, 16)+col
    return data+crc32(data).to_bytes(4, 'big')


def flipped(p, k):
    return p[:k]+bytes([p[k]^1])+p[k+1:]


def window():
    return fec.Window(SEQ, CAL, True, OWNER, FIRST, DUE)


class Control(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = fixture()
        cls.extra = fec.encode(cls.data, SEQ, CAL, True)

    def fill(self, holes, *, extras=(), skip=None):
        group = window()
        t = FIRST
        for i in extras:
            group.add(self.extra[i], OWNER, t)
            t += 1
        for i in range(1066, -1, -1):
            if i not in holes and i != skip:
                group.add(self.data[i], OWNER, t)
                t += 1
        return group

    def test_columns(self):
        self.assertEqual(len(self.extra), 16)
        for i, packet in enumerate(self.extra):
            self.assertEqual(len(packet), 1440)
            self.assertEqual(packet, independent(self.data, i))

    def test_loss_free(self):
        group = self.fill(set())
        group.add(self.data[300], OWNER, DUE-1)
        self.assertEqual(group.duplicates, 1)
        self.assertEqual(group.recover(OWNER, lambda: DUE).packets, ())
        self.assertEqual(group.data, [])
        with self.assertRaisesRegex(ValueError, 'spent'):
            group.recover(OWNER, lambda: DUE)

    def test_every_ordinal(self):
        # 67 windows. Each of the 1067 ordinals is reconstructed once.
        n = 0
        for start in range(0,1067,16):
            lost = tuple(range(start, min(start+16,1067)))
            group = self.fill(set(lost), extras=range(len(lost)))
            stamps = iter([DUE-5, DUE-4])
            result = group.recover(OWNER, lambda: next(stamps))
            self.assertEqual((result.first_ns,result.ready_ns), (FIRST,DUE-4))
            self.assertEqual(result.ordinals, lost)
            self.assertEqual(result.packets, tuple(self.data[i] for i in lost))
            n += len(lost)
        self.assertEqual(n,1067)

    def test_straddling_and_scattered(self):
        for lost in (range(13,29), range(1051,1067), (0,1,531,1066), (1066,)):
            group = self.fill(set(lost), extras=range(16))
            result = group.recover(OWNER, lambda: DUE)
            self.assertEqual(result.packets, tuple(self.data[i] for i in lost))

    def test_no_partial_repair(self):
        for lost, sent, why in (({0,16}, [0], 'collision'), ({5,6}, [5], 'missing_column'),
                                 (set(range(17)), range(16), 'too_many_holes'),
                                 ({1066}, [], 'missing_column')):
            group = self.fill(lost, extras=sent)
            with self.assertRaisesRegex(ValueError, why):
                group.recover(OWNER, lambda: DUE)
            self.assertTrue(group.closed)
            self.assertFalse(group.data)
            self.assertFalse(group.extra)

    def test_abort_and_timeout(self):
        for a,b in ((FIRST-1, DUE), (DUE-1, DUE+1), (DUE, DUE-1)):
            stamps = iter([a,b])
            group = self.fill({0}, extras=[0])
            with self.assertRaisesRegex(ValueError,'stale'):
                group.recover(OWNER, lambda: next(stamps))
            self.assertTrue(group.closed)
        group = window()
        with self.assertRaisesRegex(ValueError,'different_owner'):
            group.add(self.data[0], OWNER+1, FIRST)
        group = window()
        group.close()
        with self.assertRaisesRegex(ValueError,'spent'):
            group.add(self.data[1], OWNER, FIRST)

    def test_conflicting_data_or_column(self):
        for packet, k in ((self.data[0], 559), (self.extra[0], 155)):
            group = window()
            group.add(packet, OWNER, FIRST)
            group.add(packet, OWNER, FIRST+1)
            bad = flipped(packet, k)
            if len(bad) == 1440:
                bad = bad[:-4] + crc32(bad[:-4]).to_bytes(4,'big')
            with self.assertRaisesRegex(ValueError,'conflict'):
                group.add(bad, OWNER, FIRST+2)
            self.assertTrue(group.closed)

    def test_mixed_or_malformed(self):
        for obj, reason in ((flipped(self.data[0], 7), 'identity'),
                            (flipped(self.data[0], 19), 'identity'),
                            (flipped(self.extra[0], 7), 'bad_column'),
                            (flipped(self.extra[0], 14), 'column_crc'),
                            (flipped(self.data[-1], 113), 'padding'),
                            (flipped(self.data[4], 27), 'early_crc'),
                            (bytearray(self.data[0]), 'immutable'),
                            (self.extra[0][:-1], 'unknown_size')):
            g = window()
            with self.assertRaisesRegex(ValueError, reason):
                g.add(obj, OWNER, FIRST)
            self.assertTrue(g.closed)

    def test_avoid_unchecked_recovery(self):
        g = self.fill({0}, extras=range(16), skip=1)
        g.add(flipped(self.data[1], 550), OWNER, DUE-1)
        with self.assertRaisesRegex(ValueError, 'unexpected_syndrome'):
            g.recover(OWNER, lambda: DUE)
        # A header corruption in the missing column is caught even if
        # another layer regenerated the parity CRC.
        g = self.fill({0})
        bad = flipped(self.extra[0], 12+9)
        bad = bad[:-4]+crc32(bad[:-4]).to_bytes(4,'big')
        g.add(bad, OWNER, DUE-1)
        with self.assertRaisesRegex(ValueError, 'repaired_ordinal'):
            g.recover(OWNER, lambda: DUE)

    def test_sender_requires_a_whole_sequence(self):
        for words, why in ((self.data[:-1], 'bad_source'), (self.data[::-1], 'wrong_packet_order')):
            with self.assertRaisesRegex(ValueError, why):
                fec.encode(words, SEQ, CAL, True)


if __name__ == '__main__':
    unittest.main()
