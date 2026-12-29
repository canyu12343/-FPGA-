"""Synchronous fake Futures and scalar clocks only. No worker, sensor or files."""
from collections import Counter
from concurrent.futures import Future
import json
from types import SimpleNamespace as NS
import unittest

from recovery_timeline import MASK, TICK_MASK, Timeline


class Trial:
    def __init__(self):
        self.t = 0.
        self.timeline = Timeline(27_000_000, clock=lambda:self.t)
        self.frames, self.decisions = {}, {}
        self.auto = NS(stats=Counter(), stages={}, pending=None, job=None, live=None,
                       preview=None, hold_search=False, retry=0.)
        self.start = MASK-4

    def index(self, k):
        return (self.start+k) & MASK

    @staticmethod
    def rx(k):
        return 1.+.024*k

    def launch(self, k, gen=7, ready=False, trigger="scheduled"):
        i, auto = self.index(k), self.auto
        auto.stats["attempts"] += 1
        auto.stats[trigger] += 1
        auto.pending = NS(stamp=NS(session=(99, 12, 333, gen), number=i),
                          submitted=self.rx(k)+.001, stop=NS(requested=None, observed=None),
                          trace=dict(support_policy="two_walls", slot_wait_ms=60.,
                                     process_fit_ms=55., parallel_lid_ms=38.,
                                     prepare_votes_ms=13., SECRET_ms=81.,
                                     object_data="PRIVATE_TEXT", floor_ms=float("nan")))
        auto.job = Future()
        if ready:
            self.finish(self.rx(k)+.002)

    def finish(self, at, failure=None):
        self.t = at
        result = None if failure else dict(secret="PRIVATE_TEXT")
        self.auto.job.set_result((result, failure or "", 78.))

    def collect(self, k, flag):
        auto = self.auto
        if auto.pending.stop.observed is None:
            elapsed = 1000.*(self.rx(k)+.002-auto.pending.submitted)
            auto.stages.setdefault("submit_to_worker_collection", []).append(elapsed)
        auto.stats[flag] += 1
        if flag == "seeds":
            auto.live = object()
        auto.job = auto.pending = None

    def observe(self, k, state="waiting", *, gen=7, why=None):
        i = self.index(k)
        self.t = self.rx(k)+.004
        self.frames[i] = (gen, self.rx(k), (TICK_MASK-1000+k*642512)&TICK_MASK)
        self.decisions[i] = (gen, self.t, state)
        self.timeline.observe(self.auto, gen, i, min(8, max(k+1, 1)), self.t,
                              dict(state=state, reason=why))

    def score(self, k, seed=None, kind="live"):
        row = dict(isolated=True, first_new=self.start, stop=self.index(k), new_gen=7)
        # The receiver can admit frames the panel did not evaluate.
        for j in range(k+1):
            self.frames.setdefault(self.index(j), (7, self.rx(j), (TICK_MASK-1000+j*642512)&TICK_MASK))
        if seed is not None:
            row["origin"] = dict(kind=kind, first=self.index(seed), seed_end=self.index(seed+7),
                                 challenges=[self.index(k-1), self.index(k)])
        total = self.timeline.annotate([row], self.frames, self.decisions)
        return row["initialization"], total


class Accounting(unittest.TestCase):
    def test_old_cut_failure_cooldown_ready_and_new_window(self):
        t = Trial()
        t.launch(-3, gen=6)
        t.observe(-3, "discovering", gen=6)
        t.auto.pending.stop.requested = 1.001
        t.observe(0, "discovering")
        t.auto.pending.stop.observed = 1.035
        t.finish(1.041, "withdrawn")
        # A retired job has no submit_to_worker_collection statistic.
        t.auto.stages["submit_to_worker_collection"] = [70.]
        t.collect(2, "orphaned")
        for i in range(2, 7):
            t.observe(i)
        t.launch(7)
        t.observe(7, "discovering")
        t.finish(1.253, "inconsistent_floor")
        t.collect(11, "rejected_inconsistent_floor")
        t.auto.retry = 1.400
        for i in range(11, 20):
            t.observe(i)
        t.launch(20)
        t.observe(20, "discovering")
        t.finish(1.584)
        t.collect(25, "seeds")
        t.observe(25, "checking")
        t.observe(26, "live")
        row, total = t.score(26, seed=13)
        self.assertEqual(row["coverage"], "observed")
        self.assertEqual(total["cold_failures"], {"inconsistent_floor":1})
        self.assertEqual(row["total_ms"], 628.)
        self.assertEqual(row["first_eight_rx_ms"], 168.)
        self.assertEqual(row["first_eight_sensor_ms"], round(7*642512/27000., 3))
        self.assertEqual(row["successful_eight_sensor_ms"], row["first_eight_sensor_ms"])
        prior, failed, final = row["attempts"]
        self.assertEqual(prior["scope"], "prior")
        self.assertEqual(prior["decision"], "discarded")
        self.assertEqual(prior["stop_observed_ms"], 35.)
        self.assertIsNone(prior["collection_ms"])
        self.assertIsNone(prior["ready_to_collection_min_ms"])
        self.assertEqual(failed["ready_to_collection_min_ms"], 13.)
        self.assertEqual(failed["collection_ms"], 266.)
        self.assertEqual(final["decision"], "installed")
        self.assertTrue(final["successful_seed"])
        self.assertEqual(final["window_first_rx_ms"], 312.)
        self.assertEqual(final["window_last_rx_ms"], 480.)
        self.assertEqual(final["initialize_elapsed_ms"], 78.)
        self.assertEqual(final["stages_ms"]["parallel_lid"], 38.)
        part = row["before_seed"]
        self.assertEqual(part["span_ms"], 312.)
        self.assertEqual(part["first_eight_overlapping_job_bounds_ms"], 52.)
        self.assertEqual(part["exclusive_ms"]["prior_launch_to_stop_checkpoint"], 35.)
        self.assertEqual(part["exclusive_ms"]["prior_checkpoint_to_completion_bound"], 6.)
        self.assertEqual(part["exclusive_ms"]["prior_collection_unobserved"], 11.)
        self.assertEqual(part["exclusive_ms"]["first_eight_rx_only"], 116.)
        self.assertEqual(part["exclusive_ms"]["cooldown_sampled"], 44.)
        self.assertEqual(failed["window_rx_span_ms"], 168.)
        self.assertEqual(row["seed_end_rx_to_launch_marker_ms"], 1.)
        self.assertEqual(row["collection_marker_to_first_vote_ms"], 2.)
        self.assertEqual(row["before_seed_sensor_ms"], round(13*642512/27000., 3))
        self.assertEqual(total["current_outcomes"], {"installed":1, "rejected":1})
        for ledger in (part, row["through_decision"]):
            self.assertAlmostEqual(sum(ledger["exclusive_ms"].values()), ledger["span_ms"], 2)
        exported = json.dumps(row, allow_nan=False)
        for text in ("PRIVATE_TEXT", "SECRET", "floor_ms", "session", "crc", '"raw"', "tick"):
            self.assertNotIn(text, exported)

    def test_success_window_crosses_failed_search_and_guard(self):
        t = Trial()
        for k in range(7):
            t.observe(k)
        t.launch(7)
        t.observe(7, "discovering")
        t.finish(1.335, "inconsistent_floor")
        t.collect(14, "rejected")
        t.auto.retry = 1.95
        t.auto.stats["restart_drain"] += 1
        t.observe(14)
        t.launch(15, trigger="fresh_retries")
        t.observe(15, "discovering")
        t.finish(1.459)
        t.collect(20, "seeds")
        t.observe(20, "checking")
        t.observe(21, "live")
        detail, _ = t.score(21, seed=8)
        self.assertEqual(detail["attempts"][1]["launch_trigger"], "fresh_retries")
        self.assertEqual(detail["successful_eight_overlapping_job_bounds_ms"], 146.)
        self.assertEqual(detail["through_decision"]["exclusive_ms"]["window_guard_sampled"], 21.)
        self.assertNotIn("cooldown", detail["gate_counts"])

    def test_preview_only_and_wrong_origin_are_not_installed_boxes(self):
        t = Trial()
        for k in range(7):
            t.observe(k)
        t.launch(7)
        t.observe(7)
        t.finish(1.178, "missing_views")
        t.collect(8, "facets_nominated")
        t.auto.preview = object()
        t.observe(8, "checking")
        t.observe(9, "facets")
        detail, total = t.score(9, seed=0, kind="facets")
        self.assertEqual(detail["coverage"], "observed")
        self.assertEqual(total["current_outcomes"], {"preview_only":1})
        self.assertEqual(total["cold_failures"], {})
        self.assertEqual(total["current_worker_refusals"], {"missing_views":1})
        self.assertEqual(detail["attempts"][0]["failure"], "missing_views")
        bad, _ = t.score(9, seed=0, kind="live")
        self.assertEqual(bad["coverage"], "no_matched_attempt")
        self.assertFalse(bad["attempts"][0]["successful_seed"])

    def test_replacement_during_one_panel_update_overlap(self):
        t = Trial()
        for k in range(7):
            t.observe(k)
        t.launch(7, ready=True)
        t.observe(7, "discovering")
        t.collect(8, "seeds")
        t.auto.live = None
        t.launch(8)
        t.observe(8, "discovering")
        t.finish(1.273, "PRIVATE_TEXT")
        t.collect(12, "rejected")
        t.observe(12, "lost", why="PRIVATE_TEXT")
        detail, total = t.score(12)
        self.assertEqual(detail["coverage"], "no_verified_origin")
        self.assertNotIn("before_seed", detail)
        self.assertEqual(detail["through_decision"]["exclusive_ms"]["transition_overlap"], 1.)
        self.assertEqual(total["cold_failures"], {"other":1})
        self.assertEqual(detail["decision_failures"], {"other":1})
        self.assertNotIn("PRIVATE_TEXT", json.dumps(detail))

    def test_completion_after_timeout_is_not_credited(self):
        t = Trial()
        for k in range(7):
            t.observe(k)
        t.launch(7)
        t.observe(7, "discovering")
        t.observe(10, "discovering")
        t.finish(1.350, "inconsistent_floor")
        t.collect(16, "rejected")
        t.observe(16)
        detail, result = t.score(10)
        event, = detail["attempts"]
        self.assertEqual(event["worker"], "unobserved")
        self.assertEqual(event["decision"], "uncollected")
        self.assertIsNone(event["initialize_elapsed_ms"])
        self.assertEqual(event["stages_ms"], {})
        self.assertEqual(result["cold_failures"], {})

    def test_ready_but_uncollected_at_timeout(self):
        t = Trial()
        for k in range(7):
            t.observe(k)
        t.launch(7)
        t.observe(7, "discovering")
        t.finish(1.236, "broad_motion")
        t.observe(10, "unavailable", why="poor_signal")
        detail, total = t.score(10)
        self.assertEqual(detail["through_decision"]["exclusive_ms"]["other_ready_uncollected"], 8.)
        self.assertEqual(total["current_outcomes"], {"uncollected":1})
        self.assertEqual(total["cold_failures"], {})
        self.assertEqual(total["current_worker_refusals"], {"broad_motion":1})
        self.assertEqual(detail["decision_failures"], {"poor_signal":1})

    def test_sensor_only_frames_not_inferred_as_extra_failures(self):
        t = Trial()
        t.launch(7)
        t.observe(7, "discovering")
        t.finish(1.190, "unverified_contour")
        t.collect(8, "rejected")
        t.auto.retry = 1.220
        for i in (8, 10, 12):
            t.observe(i, "waiting", why="unverified_contour")
        detail, total = t.score(12)
        self.assertEqual(total["cold_failures"], {"unverified_contour":1})
        self.assertEqual(detail["decision_failures"], {})
        self.assertEqual(detail["observed_decisions"], 4)
        part = detail["through_decision"]
        self.assertEqual(part["exclusive_ms"]["cooldown_sampled"], 24.)
        self.assertEqual(part["exclusive_ms"]["first_eight_rx_only"], 168.)
        self.assertAlmostEqual(sum(part["exclusive_ms"].values()), part["span_ms"])

    def test_zero_preseed_and_not_isolated(self):
        t = Trial()
        for k in range(7):
            t.observe(k)
        t.launch(7)
        t.observe(7, "discovering")
        t.finish(1.178)
        t.collect(8, "seeds")
        t.observe(8, "checking")
        t.observe(9, "live")
        detail, _ = t.score(9, seed=0)
        self.assertEqual(detail["before_seed"]["span_ms"], 0.)
        self.assertEqual(detail["before_seed"]["exclusive_ms"], {})
        bad = dict(isolated=False, status="interrupted_during_acquisition")
        t.timeline.annotate([bad], {}, {})
        self.assertEqual(bad["initialization"], {"coverage":"not_isolated"})

    def test_ready_callback_late_cannot_give_negative_delay(self):
        t = Trial()
        for k in range(7):
            t.observe(k)
        t.launch(7)
        t.observe(7, "discovering")
        # The production _advance marker can precede callback dispatch.
        t.finish(1.195)
        t.collect(8, "seeds")
        t.observe(8, "checking")
        t.observe(9, "live")
        detail, _ = t.score(9, seed=0)
        event, = detail["attempts"]
        self.assertEqual(event["collection_ms"], 194.)
        self.assertEqual(event["completion_seen_ms"], 195.)
        self.assertEqual(event["ready_to_collection_min_ms"], 0.)


if __name__ == "__main__":
    unittest.main(verbosity=2)
