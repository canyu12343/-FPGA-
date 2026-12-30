"""Direct Win64 LIVE ABI differential. No frame files, build step or timing claims."""
import ctypes as ct
import unittest
from zlib import crc32

if __name__ == "__main__":
    import limits
    # Tighten both existing hard limits in this disposable test process.
    limits.RESIDENT = min(limits.RESIDENT, 96)
    limits.COMMIT = min(limits.COMMIT, 100)
    limits.restrict()
    from live_codec import BLOCK, Codec, np, planes, wire
    from geometry_v11.v20 import live_decode


LANES = 64  # Includes each position modulo 2, 4, 8, 16 and 32 pixels.
PAD = 0xD7


@unittest.skipUnless(__name__ == "__main__", "run test_vector.py directly under its memory guard")
class Vector(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.codec = Codec()
        cls.fast = staticmethod(live_decode.connect())
        slow = cls.codec.restore
        limits.need(tuple(cls.fast.argtypes) == tuple(slow.argtypes)
                    and cls.fast.restype is slow.restype is ct.c_int, "different_live_abi")
        limits.need(ct.cast(cls.fast, ct.c_void_p).value != ct.cast(slow, ct.c_void_p).value,
                    "scalar_fallback")
        cls.n = wire.COUNT
        cls.reference = planes()
        cls.source = np.empty(BLOCK + 64, "u1")
        cls.storage = [np.empty(x.nbytes + 64, "u1") for x in cls.reference]
        limits.check()

    @classmethod
    def tearDownClass(cls):
        print("VECTOR_LIMITS", limits.check())

    def layout(self, shift):
        limits.check()
        self.edges = []

        def section(store, length, residue):
            start = 16 + ((residue - store.ctypes.data) % 16)
            store.fill(PAD)
            self.edges.extend((store[:start], store[start + length:]))
            return store[start:start + length]

        payload = section(self.source, BLOCK, shift)
        self.pairs = payload.reshape(-1, 5)
        self.words = self.pairs[:, :4].view("<u2")
        # Keep uint16_t naturally aligned even when its address is not SIMD aligned.
        offsets = (2 * shift, shift + 1, shift + 3, shift + 7)
        self.actual = [section(buf, x.nbytes, off).view(x.dtype).reshape(x.shape)
                       for buf, x, off in zip(self.storage, self.reference, offsets, strict=True)]
        self.assertEqual(payload.ctypes.data % 16, shift % 16)

    def args(self, fields, bad, excluded):
        return [self.pairs.ctypes.data, BLOCK, *(a.ctypes.data for a in fields),
                self.n, bad, excluded]

    def compare_bytes(self, label):
        for name, x, y in zip(("q", "conf", "keep", "preview"),
                              self.reference, self.actual, strict=True):
            # Boolean comparison alone cannot distinguish a stored 0xff from 0x01.
            x, y = x.view("u1").ravel(), y.view("u1").ravel()
            if not np.array_equal(x, y):
                i = int(np.argmax(x != y))
                self.fail(f"{label} {name} byte {i}, expected {int(x[i])}, got {int(y[i])}")

    def compare(self, status, bad, excluded, *, oracle=False):
        limits.check()
        unchanged = crc32(self.source)
        for x in self.actual:
            x.view("u1").fill(0xCA)
        self.assertEqual(self.fast(*self.args(self.actual, bad, excluded)), status)
        self.assertEqual(crc32(self.source), unchanged)
        self.assertTrue(all(np.all(edge == PAD) for edge in self.edges), "output overrun")
        if oracle:
            self.compare_bytes("bit rules")
        for x in self.reference:
            x.view("u1").fill(0x35)
        self.assertEqual(self.codec.restore(*self.args(self.reference, bad, excluded)), status)
        self.assertEqual(crc32(self.source), unchanged)
        self.compare_bytes("registered decoder")

    def oracle(self):
        """Reconstruct words from individual bytes, including outputs on semantic errors."""
        q, conf, keep, preview = (x.ravel() for x in self.reference)
        table = np.array([0, 2, 16, 18, 128, 130, 144, 146], "u1")
        bad = excluded = 0
        illegal = False
        for first in range(0, self.n, 32768):
            end = min(self.n, first + 32768)
            p = self.pairs[first // 2:end // 2]
            words = (p[:, :4:2].astype("u2") + p[:, 1:4:2].astype("u2") * 256).ravel()
            code, flags = words % 8192, table[words // 8192]
            ok = (code > 0) & (code < 6144)
            valid = ok & ((flags & 18) == 2)
            bad += int(np.count_nonzero(~ok))
            excluded += int(np.count_nonzero(~valid))
            illegal |= bool(np.any(code > 6144))
            q[first:end] = np.where(code == 6144, 65535, code)
            conf[first:end], keep[first:end] = flags, valid
            preview[first:end:2] = (p[:, 4] % 16) * 17
            preview[first+1:end:2] = (p[:, 4] // 16) * 17
        return int(illegal), bad, excluded

    def test_every_word_and_preview_byte_in_every_lane(self):
        groups = self.n // LANES
        self.assertEqual(groups * LANES, self.n)
        # An odd multiplier is a permutation modulo 2**16. XOR with a fixed
        # lane value preserves it. Distinct neighbours expose shuffle errors.
        lanes = np.arange(LANES, dtype="u4") * 40721
        for clean in (False, True):
            for index, base in enumerate(range(0, 65536, groups)):
                with self.subTest(legal_only=clean, page=index):
                    self.layout(3 * index + int(clean))
                    for g in range(0, groups, 512):
                        stop = min(g + 512, groups)
                        r = np.arange(base + g, base + stop, dtype="u4")[:, None]
                        w = ((r * 40503) ^ lanes) & 65535
                        if clean:  # Preserve every legal word, including every 6144 flag combination.
                            w = (w & 0xE000) | np.minimum(w & 8191, 6144)
                        part = slice(g * LANES // 2, stop * LANES // 2)
                        self.words[part] = w.reshape(-1, 2)
                        self.pairs[part, 4] = ((r * 31 + lanes[:LANES//2]) & 255).ravel()
                    status, bad, excluded = self.oracle()
                    self.assertEqual(status, int(not clean))
                    self.compare(status, bad, excluded, oracle=True)

    def test_first_last_and_single_illegal_lane(self):
        self.layout(1)
        self.words.fill(0x2001)
        self.pairs[:, 4] = 0xE3
        for lane in range(LANES):
            with self.subTest(lane=lane):
                index = lane if lane < LANES // 2 else self.n - LANES + lane
                pair, pos = divmod(index, 2)
                # Spread isolated failures across the entire illegal range,
                # including the two endpoints at the very first and last pixel.
                code = 6145 + 2046 * lane // (LANES - 1)
                self.words[pair, pos] = code | ((lane % 8) << 13)
                self.compare(1, 1, 1)
                self.assertEqual(int(self.actual[0].flat[index]), code)
                if index in (0, self.n - 1):
                    self.compare(1, 0, 0)  # Illegal code precedes wrong terminal counts.
                self.words[pair, pos] = 0x2001

    def test_all_alignment_residues_and_extreme_counts(self):
        patterns = ((0x2001, 0, 0), (0xD7FF, 0, self.n),
                    (0x0000, self.n, self.n), (0xF800, self.n, self.n))
        for shift in range(16):
            with self.subTest(offset=shift):
                self.layout(shift)
                word, bad, excluded = patterns[shift % len(patterns)]
                self.words.fill(word)
                self.pairs[:, 4] = (shift << 4) | (15 - shift)
                self.assertEqual(self.oracle(), (0, bad, excluded))
                self.compare(0, bad, excluded, oracle=True)

    def test_each_counter_and_error_priority(self):
        self.layout(7)
        self.words[:, 0] = 0xA001
        self.words[:, 1] = 0x4001
        self.words[0, 0], self.words[-1, 1] = 0x3800, 0
        self.pairs[:, 4] = 0x0F
        status, bad, excluded = self.oracle()
        self.assertEqual((status, bad, excluded), (0, 2, self.n // 2 + 1))
        self.compare(0, bad, excluded, oracle=True)
        for args in ((bad - 1, excluded), (bad, excluded + 1), (bad + 1, excluded - 1),
                     (excluded, bad), (0xffffffff, 0xffffffff)):
            self.compare(2, *args)
        self.words[-1, 1] = 6145
        self.compare(1, 0xffffffff, 0xffffffff)

    def test_invalid_abi_never_writes(self):
        self.layout(15)
        self.words.fill(0xFFFF)  # Invalid ABI must take priority over illegal codes and counts.
        fields = self.args(self.actual, 0, 0)
        cases = [(i, None) for i in (0, 2, 3, 4, 5)]
        cases.extend((1, n) for n in (0, 1, BLOCK - 5, BLOCK - 1, BLOCK + 1))
        cases.extend((6, n) for n in (0, self.n - 1, self.n + 1))
        before = tuple(map(crc32, self.storage))
        for i, value in cases:
            with self.subTest(argument=i, value=value):
                args = fields.copy()
                args[i] = value
                for fn in (self.codec.restore, self.fast):
                    self.assertEqual(fn(*args), -1)
                    self.assertEqual(tuple(map(crc32, self.storage)), before)
        for fn in (self.codec.restore, self.fast):
            with self.assertRaises(ct.ArgumentError):
                fn(*fields[:-1], object())
            self.assertEqual(tuple(map(crc32, self.storage)), before)
        # The registered decoder also handles STILL. Only the LIVE entry must reject it.
        still = np.zeros(wire.STILL * wire.PAYLOAD, "u1")
        fields[:2] = [still.ctypes.data, still.nbytes]
        fields[-2:] = [self.n, self.n]
        self.assertEqual(self.fast(*fields), -1)
        self.assertEqual(tuple(map(crc32, self.storage)), before)
        limits.check()


if __name__ == "__main__":
    unittest.main()
