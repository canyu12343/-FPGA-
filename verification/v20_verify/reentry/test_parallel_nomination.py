"""No board. Compare the parallel process tree with the serial nomination."""
from unittest import TestCase, main
from unittest.mock import Mock

import test_cold_slot as original
from geometry_v11.v20.reentry import parallel_nomination as pn
from geometry_v11.v19 import cold_kernel


class SplitSlot(original.SlotTests):
    parallel = True

    def test_exact_three_way_result_and_cleanup(self):
        trace = {}
        state, reason, _ = original.ac.initialize(
            self.rx.geom, self.frames, self.rays, refinement="refine", uprights=False,
            temporal_guard=True, facet_slot=[], paired_floor=True, trace=trace, slot=self.box)
        self.assertIsNotNone(state, reason)
        if cold_kernel.library() is not None:
            for key in ("parallel_rim_ms", "parallel_lid_ms", "parallel_elapsed_ms"):
                self.assertGreater(trace[key], 0)
        self.assertFalse(any(memoryview(self.box._helpers.channel.buffer).cast("B")))


class Protocol(TestCase):
    def test_tag_order_role_and_type(self):
        tag = (7, 546, True)
        p = Mock()
        p.poll.return_value = True
        for packet in (("rim", tag, "ok", [], 1.), ("lid", (6, 546, True), "ok", {}, 1.),
                       ("lid", (7, 566, True), "ok", {}, 1.), ("lid", tag, "ok", [], 1.)):
            p.recv.return_value = packet
            with self.assertRaises(RuntimeError):
                pn._reply(p, "lid", tag)
        p.recv.return_value = ("lid", tag, "ok", {"reason": "no_lid"}, 17.)
        self.assertEqual(pn._reply(p, "lid", tag)[1]["reason"], "no_lid")

    def test_expired_worker_and_slab_change(self):
        p = Mock()
        p.poll.return_value = False
        with self.assertRaisesRegex(RuntimeError, "timeout"):
            pn._reply(p, "rim", (1, 7, False))
        a = bytearray(pn.SIZE)
        tag = 1, pn.zlib.crc32(a), True
        pn._check(a, tag)
        a[-1] ^= 1
        with self.assertRaisesRegex(RuntimeError, "evidence_changed"):
            pn._check(a, tag)


if __name__ == "__main__":
    main()
