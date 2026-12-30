"""Synthetic OSH4 datagrams through both installed receiver paths. No sockets or files."""
from itertools import chain
import unittest
from zlib import crc32

if __name__ == "__main__":
    import limits
    limits.RESIDENT = min(limits.RESIDENT, 96)
    limits.COMMIT = min(limits.COMMIT, 100)
    limits.restrict()
    from live_codec import native, np, reference, wire
    from geometry_v11.v20 import live_decode as vec


FIELDS = ("q", "conf", "trusted", "preview")
HEADERS = ("profile", "seq", "tick", "dt", "line_l", "line_r", "crc", "invalid",
           "excluded", "commit_ticks", "first_s", "complete_s", "segment", "full",
           "confidence_mask")
PEER = ("127.0.0.1", 6160)
FOREIGN = ("127.0.0.1", 6161)
PERIOD = 647333


def fingerprint(fields):
    return tuple(crc32(np.ascontiguousarray(x)) for x in fields)


def exposure(seed, full, illegal):
    """Generate one seven-byte raster and independent expected output signatures."""
    f = np.empty((wire.HEIGHT, wire.WIDTH), wire.DTYPE)
    x = np.arange(wire.WIDTH, dtype="u2")
    y = np.arange(wire.HEIGHT, dtype="u2")[:, None]
    f["raw_left"], f["raw_right"], f["right"] = seed, seed + 37, seed + 29
    f["left"] = (7*x + 13*y + seed) % 256
    q, c = f["disp_q"], f["conf"]
    q[:] = (5*x + 3*y + seed) % 6144
    q[::13, ::11] = 65535
    q[0, :4] = (0, 1, 6143, 65535)
    c[:] = (x + 9*y + seed) % 256
    ok = (q > 0) & (q < 6144)
    trusted = ok & ((c & 18) == 2)
    bad = wire.COUNT - int(np.count_nonzero(ok))
    excluded = wire.COUNT - int(np.count_nonzero(trusted))
    expected = fingerprint((q, c if full else c & wire.CONF_LIVE, trusted,
                            f["left"] if full else (f["left"] >> 4) * 17))
    if full:
        if illegal:
            q[-1, -1] = 6145
        payload = memoryview(f).cast("B").toreadonly()
    else:
        payload = reference.live(f)
        if illegal:
            payload = bytearray(payload)
            payload[-3:-1] = b"\x01\x18"  # Second little-endian word of the last pair.
    return payload, bad, excluded, expected


class Stream:
    """Feed the same packet or borrowed IOCP batch to both decoders in lockstep."""
    def __init__(self, case, swap, batch):
        self.case, self.batch = case, batch
        self.profile = wire.Profile(0x06000001, 3, 10, swap, PEER)
        self.slow = native.Decoder(self.profile)
        self.fast = vec.receiver(self.profile)
        case.assertIsNot(self.fast.lib, self.slow.lib)
        case.assertIs(self.fast.lib.osh4_span, self.slow.lib.osh4_span)
        self.time = 1.
        self.expected = {}
        self.emitted = []
        if batch:
            self.buffer = native.Buffer()
            self.view = memoryview(self.buffer).cast("B")
            self.start = self.used = 0

    def outputs(self, slow, fast):
        t = self.case
        t.assertEqual(len(slow), len(fast))
        for a, b in zip(slow, fast, strict=True):
            for name in HEADERS:
                t.assertEqual(getattr(a, name), getattr(b, name), name)
            full, tick, crc, bad, excluded, expected = self.expected[a.seq]
            t.assertEqual((a.profile, a.full, a.tick, a.crc, a.invalid, a.excluded),
                          (self.profile, full, tick, crc, bad, excluded))
            t.assertEqual((a.dt, a.line_l, a.line_r, a.commit_ticks), (-2, 865, 863, PERIOD))
            t.assertLess(a.first_s, a.complete_s)
            t.assertEqual(fingerprint(getattr(a, k) for k in FIELDS), expected)
            for name in FIELDS:
                x, y = getattr(a, name), getattr(b, name)
                t.assertEqual(x.shape, (wire.HEIGHT, wire.WIDTH))
                t.assertEqual((x.shape, x.dtype), (y.shape, y.dtype))
                t.assertFalse(x.flags.writeable or y.flags.writeable)
                if name == "trusted":
                    x, y = x.view("u1"), y.view("u1")
                t.assertTrue(np.array_equal(x, y), name)
            if full:
                t.assertFalse(a.pixels.flags.writeable or b.pixels.flags.writeable)
                t.assertEqual(crc32(a.pixels), crc)
                t.assertTrue(np.array_equal(a.pixels.view("u1"), b.pixels.view("u1")))
            else:
                t.assertIsNone(a.pixels)
                t.assertIsNone(b.pixels)
            self.emitted.append((a.seq, a.segment, full))

    def flush(self):
        if self.batch and self.used > self.start:
            self.outputs(self.slow.batch(self.buffer, self.used, self.start),
                         self.fast.batch(self.buffer, self.used, self.start))
            self.case.assertEqual(self.slow.counts, self.fast.counts)
            # Alternate an ordinary buffer with one having an already-consumed prefix.
            self.start = self.used = 3 if self.start == 0 else 0

    def packet(self, data, match):
        self.time += 1. / 131072
        if self.batch:
            offset = self.used * native.STRIDE
            native.ABI.pack_into(self.buffer, offset, self.time, len(data), int(match))
            offset += native.ABI.size
            self.view[offset:offset+len(data)] = data
            self.used += 1
            if self.used == native.BATCH:
                self.flush()
        else:
            peer = PEER if match else FOREIGN
            a = self.slow.push(data, peer, self.time)
            b = self.fast.push(data, peer, self.time)
            if a is not None or b is not None:
                self.outputs([] if a is None else [a], [] if b is None else [b])

    def send(self, seq, full=False, fault=""):
        limits.check()
        p = self.profile
        seed = len(self.expected) + 1
        tick = seed * PERIOD
        payload, bad, excluded, expected = exposure(seed, full, fault == "illegal")
        count = wire.STILL if full else wire.LIVE
        self.case.assertEqual(len(payload), count * wire.PAYLOAD)
        checksum = crc32(payload)
        self.expected[seq] = full, tick, checksum, bad, excluded, expected
        # Semantic faults retain valid packet and frame CRCs. The old decoder
        # must reach the intended check instead of rejecting an earlier layer.
        tail = (checksum ^ int(fault == "frame_crc"), bad + int(fault == "invalid"),
                excluded + int(fault == "excluded"), 0 if fault == "certificate" else PERIOD)
        order = range(count)
        if fault == "reordered":
            order = chain(range(count - 2), (count - 1, count - 1, count - 2))
        for i in order:
            if fault == "drop" and i == 317:
                continue
            terminal = i == count - 1
            if terminal and fault == "timeout":
                self.time += .25
            flags = (int(p.swap) << 2) | (int(full) << 1) | int(terminal)
            if terminal and fault == "wrong_swap":
                flags ^= 4
            header = wire.HEAD.pack(b"OSH4", seq, i, count, wire.WIDTH, wire.HEIGHT,
                                    p.calib_id, p.cfg_epoch, tick, p.session_id, -2, 865, 863,
                                    flags, 6, 56 if full else 20, 1,
                                    *(tail if terminal else (0, 0, 0, 0)))
            body = header + bytes(payload[i*wire.PAYLOAD:(i+1)*wire.PAYLOAD])
            wrong = fault == "packet_crc" and i == count - 2
            packet = body + wire.CRC.pack(crc32(body) ^ int(wrong))
            self.packet(packet, not (fault == "foreign" and i == 317))
        # Keep a partial batch across the next sequence boundary.
        self.case.assertEqual(self.slow.counts, self.fast.counts)

    def finish(self, emitted, counts):
        self.flush()
        t = self.case
        t.assertEqual(self.emitted, emitted)
        t.assertEqual(self.slow.counts, self.fast.counts)
        for attr in ("high", "active", "last_tick", "segment", "last_time"):
            t.assertEqual(getattr(self.slow, attr), getattr(self.fast, attr))
        actual = dict(self.slow.counts)
        accelerated = actual.pop("fast_packets", 0)
        t.assertEqual(accelerated > 0, self.batch)
        t.assertEqual(actual, counts)
        for d in (self.slow, self.fast):
            t.assertIsNone(d.active)
            t.assertIsNone(d.data)
            t.assertIsNone(d.seen)
        limits.check()


@unittest.skipUnless(__name__ == "__main__", "run test_packets.py directly under its guard")
class Packets(unittest.TestCase):
    def scenario(self, script, emitted, counts, swap=False):
        for batch in (False, True):
            with self.subTest(swap=swap, batch=batch):
                stream = Stream(self, swap, batch)
                for args in script:
                    stream.send(*args)
                stream.finish(emitted, counts)

    def test_live_still_swap_wrap_and_reordered_terminal(self):
        for swap in (False, True):
            self.scenario([(wire.MASK32, False), (0, False, "reordered"), (1, True), (2, False)],
                          [(wire.MASK32, 0, False), (0, 0, False), (1, 0, True), (2, 0, False)],
                          dict(live=3, still=1, duplicate=1), swap)

    def test_hole_missing_sequence_foreign_peer_and_recovery(self):
        self.scenario([(10,), (11, False, "drop"), (12,), (14,), (15, False, "foreign"), (16,)],
                      [(10, 0, False), (12, 1, False), (14, 2, False), (16, 3, False)],
                      dict(live=4, missing=1, incomplete=2, aborted=2, foreign=1))

    def test_bad_code_and_counts_in_both_formats(self):
        self.scenario([(1, False, "illegal"), (2, True, "illegal"), (3, False, "invalid"),
                       (4, True, "excluded"), (5, False, "excluded"), (6, False, "certificate"),
                       (7,), (8, True)],
                      [(7, 6, False), (8, 6, True)],
                      dict(live=1, still=1, illegal_code=2, point_count=3, certificate=1, aborted=6))

    def test_transport_faults_do_not_transfer_authority(self):
        self.scenario([(1,), (2, False, "packet_crc"), (3, False, "frame_crc"),
                       (4, False, "wrong_swap"), (5, False, "timeout"), (6,)],
                      [(1, 0, False), (6, 4, False)],
                      dict(live=2, packet_crc=1, frame_crc=1, header=1,
                           timeout=1, late=2, aborted=4), swap=True)

    @classmethod
    def tearDownClass(cls):
        print("PACKET_LIMITS", limits.check())


if __name__ == "__main__":
    unittest.main()
