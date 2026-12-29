"""No external samples. Keep the motion and unmodified visits fixed."""
import json
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import patch

import sequence as engine
import sequence_score as judge


def visits(*states):
    rows = [{"original_available": ok, "reason": "ok" if ok else "no_supported_transition",
             "proposal": {"value": value}} for ok, value in states]
    return {"frozen": json.dumps({"independent": rows})}


def receipt():
    return dict(fallback=True, checks=[dict(axis=1, sign=-1, location=x)
                                      for x in (10., 10.25, 10.)], drift=.25)


class Test(unittest.TestCase):
    def test_only_initial_failures(self):
        for reason in ("ok", "empty", "scene_motion", "no_crease"):
            original = Obj(reason=reason)
            with patch.object(engine.still_fast, "prepare", return_value=original), \
                    patch.object(engine.split, "prepare", side_effect=AssertionError):
                result, trial = engine.observed([], {})
            self.assertIs(result, original)
            self.assertFalse(trial["fallback"])

    def test_changed_exposures_are_fatal(self):
        before = Obj(reason="no_supported_transition", signatures=(123,))
        after = Obj(ordinary=True, reason="ok", signatures=(124,))
        with patch.object(engine.still_fast, "prepare", return_value=before), \
                patch.object(engine.split, "prepare", return_value=(after, receipt())):
            with self.assertRaisesRegex(ValueError, "wrong_fallback"):
                engine.observed([], {})
            after.signatures = (123,)
            self.assertIs(engine.observed([], {})[0], after)
            after.ordinary = False
            self.assertIs(engine.observed([], {})[0], before)

    def test_unchanged_ordinary_required(self):
        base = visits((True, 1), (False, None), (True, 2))
        replacement = visits((True, 1), (True, 6), (True, 2))
        records = [dict(fallback=False), receipt(), dict(fallback=False)]
        engine.same_unaffected(base, replacement, records)
        bad = visits((True, 7), (True, 6), (True, 2))
        with self.assertRaisesRegex(ValueError, "changed_untouched_view"):
            engine.same_unaffected(base, bad, records)
        with self.assertRaisesRegex(ValueError, "replaced_original"):
            engine.same_unaffected(replacement, replacement, records)
        records[1]["drift"] = .1
        with self.assertRaisesRegex(ValueError, "changed_checks"):
            engine.same_unaffected(base, replacement, records)

    def test_no_retroactive_tail(self):
        shots = [tuple(range(11)) for _ in range(3)]
        with patch.object(engine, "read_and_freeze", return_value=(Obj(payload=b"p"), [])) as fit, \
                patch.object(engine, "check_tails", return_value=dict(vote=1)) as review:
            out, _ = engine.predict(shots, {})
            fit.assert_called_once_with([tuple(range(8))]*3, {})
            review.assert_called_once()
            self.assertEqual(out["frozen"], "p")
            with self.assertRaisesRegex(ValueError, "recheck"):
                judge.verify_tails("wrong", dict(out, review={}), shots)

    def test_missing_and_reordered_views(self):
        shots = [tuple(range(11)), (), tuple(range(11))]
        self.assertEqual(engine.predict(shots, {}), (dict(skipped="incomplete_stops"), []))
        motion = dict(trace=[1], result=None, intervals=[[1, 11]])
        doc = dict(counts=[11, 0, 11], temporal=motion)
        engine.same_selection(doc, shots, motion)
        with self.assertRaisesRegex(ValueError, "missing_history"):
            engine.same_selection(doc, shots[1:]+shots[:1], motion)
        with self.assertRaisesRegex(ValueError, "motion_changed"):
            engine.same_selection(doc, shots, dict(motion, trace=[2]))
        with self.assertRaisesRegex(ValueError, "false_skip"):
            judge.verify_tails("wrong", dict(skipped="incomplete_stops"), [shots[0]]*3)

    def test_versions(self):
        files = engine.versions()
        for module in ("sequence", "sequence_score", "observed", "split"):
            self.assertIn("verification/v20_verify/planar_boundary/"+module+".py", files)
        engine.unchanged(files)


if __name__ == "__main__":
    unittest.main()
