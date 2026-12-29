"""Exercise the real controller with synthetic packets and a refusal worker."""
from concurrent.futures import Future
from types import SimpleNamespace
import time
import unittest
from unittest.mock import patch

from dev_roll import np
from test_flank import Receiver, Scene, grid, sample, DTYPE
from geometry_v11.v19 import acquire
from geometry_v11.v19.session import Automatic


class Replacement(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        scene = Scene()
        cls.cam = scene.cam
        view = scene.render()
        cls.pixels = [sample(view, i) for i in range(25)]

    def setUp(self):
        self.rx = Receiver(self.cam, 42)
        self.ctrl = Automatic(self.rx.geom, grid(), refinement="refine",
                              temporal_guard=True, open_faces=True)
        self.ctrl.paired_floor = self.ctrl.auto_scope = True
        self.addCleanup(self.ctrl.close)
        self.calls = []
        self.motion = .7
        self.refusal = "inconsistent_floor"
        self.base = time.perf_counter()
        self.start = 0
        self.segment = 1
        submit = patch.object(self.ctrl.pool, "submit", self.reject)
        submit.start()
        self.addCleanup(submit.stop)

    def reject(self, fn, geom, ring, *args, **kwargs):
        self.assertIs(fn, acquire.initialize)
        self.assertTrue(kwargs["auto_scope"])
        self.calls.append(tuple(f["frame_id"] for f in ring))
        kwargs["trace"].update(motion=self.motion,
                               support_policy="two_walls" if self.motion > 1. else "whole_frame")
        return Future()

    def frame(self, i, *, skip=False, raw=None):
        with patch("time.perf_counter", return_value=self.base+i/42.):
            args = self.rx.emit(self.pixels[i] if raw is None else raw,
                                self.start+i, segment=self.segment)
            if not skip:
                row = self.ctrl.update(*args)
                self.assertNotIn("box", row)
                self.assertNotIn(row["state"], ("facets", "live", "pose", "unavailable"))
                return row

    def advance(self, a, b):
        for i in range(a, b):
            self.frame(i)

    def refuse(self):
        self.ctrl.job.set_result((None, self.refusal, 98.))

    def seed(self):
        self.advance(0, 8)
        self.assertEqual(len(self.calls), 1)

    def veto(self):
        self.seed()
        def moved(*unused):
            raise ValueError("motion_at_object")
        self.ctrl.job.set_result((SimpleNamespace(challenge=moved, eye_keys=self.ctrl.pending.burst_eyes),
                                  "", 20.))
        self.assertEqual(self.frame(8)["reason"], "motion_at_object")
        self.assertFalse(self.ctrl.live)
        self.assertIsNotNone(self.ctrl.restart)

    def test_one_shortcut_after_floor_failure(self):
        self.seed()
        self.advance(8, 11)
        self.refuse()
        self.advance(11, 16)
        self.assertEqual(self.calls, [tuple(range(8)), tuple(range(8, 16))])
        self.refuse()
        self.advance(16, 25)
        self.assertEqual(len(self.calls), 2)
        self.assertEqual(self.ctrl.stats["fresh_retries"], 1)
        self.assertEqual(self.ctrl.stats["floor_revisit_offered"], 1)
        self.assertEqual(self.ctrl.votes, 0)

    def test_scene_wake_cannot_recycle_last_two(self):
        self.seed()
        self.refuse()
        self.ctrl.thumbnail[:36] = -900
        self.advance(8, 15)
        self.assertEqual(len(self.calls), 1)
        self.frame(15)
        self.assertEqual(self.calls[-1], tuple(range(8, 16)))

    def test_mixed_burst_rollover_and_early_wakeup(self):
        self.start = 0xfffffff4
        self.motion = 1.1
        self.seed()
        self.refuse()
        self.advance(8, 15)
        self.assertEqual(len(self.calls), 1)
        self.frame(15)
        self.assertEqual(self.calls[-1], tuple((self.start+i) & 0xffffffff for i in range(8, 16)))
        self.assertEqual(self.ctrl.stats["floor_revisit_offered"], 0)

    def test_skipped_ui_after_motion_preserves_boundary(self):
        self.veto()
        serial = self.ctrl.serial
        for i in range(9, 14):
            self.frame(i, skip=True)
        self.advance(14, 16)
        self.assertGreater(self.ctrl.serial, serial)
        self.assertEqual(len(self.calls), 1)
        self.frame(16)
        self.assertEqual(self.calls[-1], tuple(range(9, 17)))
        self.assertEqual(self.ctrl.stats["restart_submitted"], 1)
        self.assertIsNone(self.ctrl.restart)

    def test_ready_new_receive_generation_not_delayed(self):
        self.veto()
        self.segment += 1
        self.start = -9
        self.rx.ring.clear()
        for i in range(9, 16):
            self.frame(i, skip=True)
        self.frame(16)
        self.assertEqual(len(self.calls), 2)
        self.assertEqual(self.calls[-1], tuple(range(8)))

    def test_coalesced_rejected_eye_cannot_be_reused_as_a_new_pair(self):
        # k=0 was in the first solver window, but was never displayed.
        for i in range(7):
            self.frame(i, skip=True)
        self.frame(7)
        self.refuse()
        self.advance(8, 15)
        x = np.frombuffer(self.pixels[15], DTYPE).copy()
        x["raw_left"] = np.frombuffer(self.pixels[0], DTYPE)["raw_left"]
        self.frame(15, raw=x.tobytes())
        self.assertEqual(len(self.calls), 1)
        self.assertEqual(self.ctrl.stats["guard_repeated_restart_eye"], 1)
        self.assertIsNotNone(self.ctrl.restart)
        self.advance(16, 24)
        self.assertEqual(self.calls[-1], tuple(range(16, 24)))

    def test_no_fast_retry_for_ambiguous_scene(self):
        self.refusal = "competing_foreground"
        self.seed()
        self.refuse()
        self.advance(8, 24)
        self.assertEqual(len(self.calls), 1)
        self.assertIsNone(self.ctrl.revisit)


if __name__ == "__main__":
    unittest.main()
