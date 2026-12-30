"""Trigger integration. Only the deliberately missing first direct link is forced."""
import sys
from pathlib import Path
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"turn_compare"))
from test_station import owner, CompareTrigger, exposure, packets
from geometry_v11.v20.turn_compare import identity


class TestRetake(unittest.TestCase):
    def begin(self):
        desk = CompareTrigger(owner())
        self.addCleanup(desk.close)
        a = exposure(desk, "aimed", list(packets(32, 0)))
        state, first = desk.series, desk._context
        scope = desk.stream.turn_scope
        b = 32 + desk.series.target.turn
        with patch.object(identity, "has_pair", return_value=False) as missing:
            lost = exposure(desk, a["next"], list(packets(b, 1)))
        missing.assert_called_once()
        self.assertEqual(lost["phase"], "retake")
        self.assertEqual((lost["retained"], lost["discarded"]), (108, 192))
        self.assertEqual(lost["total"], 1)
        self.assertFalse(set(lost) & {"next", "next_view", "frames", "mm", "summary"})
        self.assertFalse(lost["metric_authorized"] or lost["accuracy_verified"])
        self.assertIs(desk.series, state)
        self.assertIs(desk._context.prior, first.prior)
        self.assertEqual(desk.stream.turn_scope, scope)
        self.assertEqual(desk._context.until, first.until)
        self.assertEqual(desk._context.token, a["next"])
        self.assertIsNone(desk._pending)
        with self.assertRaisesRegex(ValueError, "expired_series"):
            desk.keep(lost["request"], a["next"])
        return desk, a["next"], b

    def test_good_retake(self):
        desk, token, b = self.begin()
        step = exposure(desk, token, list(packets(b, 2)))
        self.assertEqual(step["turn_comparison"]["links"], 1)
        self.assertEqual(step["frames"], [108, 276])
        with patch.object(identity, "link", wraps=identity.link) as final:
            result = exposure(desk, step["next"], list(packets(b+desk.series.target.turn, 3)))
        final.assert_called_once()
        self.assertEqual(result["frames"], [108, 276, 360])
        self.assertEqual(result["turn_comparison"]["links"], 3)
        self.assertEqual(result["turn_comparison"]["kind"], "compared")
        self.assertIsNone(desk._context)
        self.assertIsNone(desk.series)

    def test_too_many_misses(self):
        desk, token, b = self.begin()
        with patch.object(identity, "has_pair", return_value=False), self.assertRaisesRegex(
                ValueError, "print_gap_twice"):
            exposure(desk, token, list(packets(b, 2)))
        self.assertIsNone(desk._context)
        self.assertIsNone(desk.series)
        self.assertIsNone(desk.stream.turn_scope)

    def test_rejected_exposures_never_vote(self):
        desk, token, b = self.begin()
        with self.assertRaisesRegex(ValueError, "print_retry_replay"):
            exposure(desk, token, list(packets(b, 1)))
        self.assertIsNone(desk.series)
        self.assertIsNone(desk._context)

    def test_retimed_replay(self):
        desk, token, b = self.begin()
        batch = list(packets(b, 1))
        for f in batch:
            f["frame_id"] += 84
            f["seconds"] += 2.
            f["certificate"]["tick"] += 84*642512
        with self.assertRaisesRegex(ValueError, "print_retry_replay"):
            exposure(desk, token, batch)
        self.assertIsNone(desk._context)
        self.assertIsNone(desk.series)


if __name__ == "__main__":
    unittest.main()
