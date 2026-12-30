"""No board. Compare the parallel process tree with the serial nomination."""
from unittest import TestCase, main
from unittest.mock import Mock

import test_cold_slot as original
from geometry_v11.v20.reentry import parallel_nomination as pn
from geometry_v11.v19 import cold_kernel


class SplitSlot(original.SlotTests):
    parallel = True

    def test_cancel_during_local_preparation_and_reuse(self):
        for when in ("prepare_votes", "prepare_light", "prepared"):
            with self.subTest(stage=when):
                def cancel(stage):
                    if stage == when:
                        raise original.work_cut.Retired(when)
                with self.assertRaises(original.work_cut.Retired):
                    self.box.fit(self.raw, original.live.CAM, self.rays, {}, cancel)
                self.assertFalse(self.box._pixels.view("u1").any())
        self.obtain()

    def test_deferred_exclusion_is_exact_and_single_use(self):
        from geometry_v11.v20.reentry.prepare_burst import Prepare
        from geometry_v11.v19 import burst_fast
        from geometry_v11.quality.scoped_motion import Zones
        np = original.np
        mask = np.zeros((480, 640), bool)
        mask[12:350:2, 31::3] = True
        zones = Zones(1.8, .45, mask)
        expected = burst_fast.evidence(self.raw, zones)
        prep = Prepare(self.raw, {})
        prep.run(lambda _: None)
        with self.assertRaisesRegex(RuntimeError, "different_prepared_exposure"):
            prep.consume(self.raw[::-1], zones)
        actual = prep.consume(self.raw, zones)
        for attr in ("med", "pairs", "pool", "eyes"):
            np.testing.assert_array_equal(getattr(expected, attr), getattr(actual, attr))
        for a, b in zip(expected.observed, actual.observed, strict=True):
            np.testing.assert_array_equal(a, b)
        self.assertIsNone(prep.votes)
        with self.assertRaisesRegex(RuntimeError, "different_prepared_exposure"):
            prep.consume(self.raw, zones)

    def test_exact_three_way_result_and_cleanup(self):
        trace = {}
        state, reason, _ = original.ac.initialize(
            self.rx.geom, self.frames, self.rays, refinement="refine", uprights=False,
            temporal_guard=True, facet_slot=[], paired_floor=True, trace=trace, slot=self.box)
        self.assertIsNotNone(state, reason)
        if cold_kernel.library() is not None:
            for key in ("parallel_rim_ms", "parallel_lid_ms", "parallel_elapsed_ms"):
                self.assertGreater(trace[key], 0)
        requested = pn._requested_rim()
        from geometry_v11.v20.reentry import shared_refit
        if shared_refit.requested():
            self.assertIn(trace.get("shared_refit"), ("selected","retained"))
            self.assertIsInstance(trace.get("shared_refit_attempts"), int)
        else:
            self.assertNotIn("shared_refit", trace)
        self.assertEqual(self.box.rim_identity, requested)
        self.assertEqual(trace.get("rim_native_sha256"), requested[1] if requested else None)
        if requested:
            self.assertEqual(trace["parallel_rim_native_ms"], trace["parallel_rim_ms"])
        else:
            self.assertNotIn("parallel_rim_native_ms", trace)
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
