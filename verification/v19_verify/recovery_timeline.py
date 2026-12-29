"""Passive, scalar-only diagnostics for the receive-only omission trial.

No station hooks are replaced. The existing panel observer samples the
controller after each decision and attaches one timestamp callback to a
new Future. Summaries are made after shutdown, never during a decision.
The exposed launch and collection markers are the start of _process
and _advance respectively. Ready time is a lower bound on the wait for
collection. No interval in this report measures CPU consumption.
"""
from collections import Counter
from dataclasses import dataclass, field
import math
import time


MASK = (1 << 32)-1
TICK_MASK = (1 << 64)-1
STAGES = ("decode", "scope", "slot_copy", "slot_wait", "slot_clear", "slot_restore",
          "process_fit", "prepare_votes", "prepare_light", "evidence", "floor", "lid",
          "sides", "parallel_copy", "parallel_elapsed", "parallel_rim", "parallel_lid",
          "confirm", "review", "tracker", "light_reference", "walls", "facets", "compact",
          "half_check", "review_half_check")
# No exception bodies or arbitrary trace keys. Unknown values are counted
# explicitly, without printing or trying to infer their underlying cause.
REASONS = frozenset("""
    withdrawn inconsistent_floor weak_floor_consensus no_lower_span no_horizontal_span
    poor_sample_span sparse_confirmed_floor no_ground_direction partial_floor
    too_few_floor_returns unstable_wall unresolved_uprights ambiguous_border
    weak_optical_border ambiguous_silhouette no_exterior_step moved_surface
    broad_motion motion_at_object motion_near_object global_lighting_change
    discontinuity replayed_burst_eye repeated_exposure repeated_eye poor_signal
    invalid_initial_header missing_views missing_wall_range no_roof_range
    insufficient_edges lost_second_surface lost_binocular_edges different_surface
    changed_surface not_a_new_frame local_occlusion nearer_occlusion stale_result
    poor_current_fit moving_box outside_local_range no_translation_consensus
    asymmetric_motion no_stable_samples no_elevated_stack no_upright_consensus
    single_plane_explains_corner broken_outline inconsistent_reprojection
    left_native_conflict right_native_conflict left_native_sparse right_native_sparse
    local_support_required unobserved_floor competing_boxes confirming settling
    confirming_facets changed_after_gap late_exposure frame_mismatch
    nonmonotonic_exposure unverified_locator unsynchronized detached_measurement
    missing_facet_witness late_burst nonmonotonic_arrival reused_receipt
    repeated_restart_exposure repeated_restart_eye cross_restart_window wrong_burst_end
    cross_segment_window not_after_withdrawal no_exposure
    floor_ill_conditioned wall_or_ceiling unresolved_outer_edge unresolved_silhouette
    edge_on_plane invalid_cuboid two_walls_required unobserved_background unverified_contour
    short_face_unresolved sparse_held_face grazing_plane missing_fold degenerate_wall
    clipped_hull overlapping_motion unbound_evidence temporal_surface_conflict
    invalid_probe_address unobservable_surface footprint_too_small unsupported_method
    inside_horizontal_width indistinguishable_outline no_consistent_boundaries
    unverified_short_side wall_continues no_complete_pair competing_solids
    no_strong_pixels unresolved_held_face degenerate_held_wall unsupported_fold_angle
    flat_held_wall nonorthogonal_held_walls inconsistent_held_seam negative_sparse_gain
    """.split())


def _reason(value):
    return value if isinstance(value, str) and value in REASONS else "other"


def _ms(seconds):
    return round(1000.*seconds, 3)


def _stamp(value, origin):
    return None if value is None else _ms(value-origin)


@dataclass
class Attempt:
    number: int
    generation: int
    end_id: int
    launch: float
    seen: float
    accepted_count: int
    preview_count: int
    orphan_count: int
    finished: float = None
    collected: float = None
    absent: float = None
    requested: float = None
    observed: float = None
    decision: str = "uncollected"
    worker: str = "unobserved"
    failure: str = None
    trigger: str = "unobserved"
    duration_ms: float = None
    policy: str = "unknown"
    stages: dict = field(default_factory=dict)

    def completion(self, future, clock, trace):
        self.finished = clock()
        if future.cancelled():
            self.worker = "cancelled"
            return
        if future.exception() is not None:
            self.worker = "exception"
            return
        # Only called once the Future is complete. Do not retain the result,
        # frame, ticket, trace, camera identity or the Future in this record.
        value, why, elapsed = future.result()
        self.worker = "proposal" if value is not None else "refused"
        if value is None:
            self.failure = _reason(why)
        if math.isfinite(elapsed) and elapsed >= 0.:
            self.duration_ms = round(float(elapsed), 3)
        mode = trace.get("support_policy")
        if mode in ("two_walls", "whole_frame"):
            self.policy = mode
        for name in STAGES:
            v = trace.get(name+"_ms")
            if type(v) in (int, float) and math.isfinite(v) and v >= 0.:
                self.stages[name] = round(v, 3)

    def close(self, auto, now):
        self.absent = now
        if auto.stats["orphaned"] > self.orphan_count:
            self.decision = "discarded"
        elif auto.stats["seeds"] > self.accepted_count:
            self.decision = "installed"
        elif auto.stats["facets_nominated"] > self.preview_count:
            self.decision = "preview_only"
        else:
            self.decision = "rejected"
        # session._advance omits its collection metric on cooperative cuts.
        # Never borrow the previous task's metric in that branch.
        if self.observed is None:
            timings = auto.stages.get("submit_to_worker_collection")
            if timings:
                candidate = self.launch + timings[-1]/1000.
                if self.launch <= candidate <= now+1.e-8:
                    self.collected = min(candidate, now)


@dataclass(frozen=True)
class Sample:
    at: float
    gate: str
    retry: float
    rejection: str


class Timeline:
    def __init__(self, clock_hz, clock=time.perf_counter):
        self.clock_hz = clock_hz
        self.clock = clock
        self.attempts = []
        self.samples = {}
        self.active = self._stop = None
        self._restart = 0
        self._triggers = Counter()
        self._preview_checks = 0

    def observe(self, auto, generation, number, ring_length, now, solid):
        """Panel thread only. No call into any selection or admission rule."""
        pending, job = auto.pending, auto.job
        serial = auto.stats["attempts"]
        if self.active is not None:
            self.active.requested = self._stop.requested
            self.active.observed = self._stop.observed
            if pending is None or self.active.number != serial:
                self.active.close(auto, now)
                self.active = self._stop = None
        if pending is not None and job is not None and self.active is None:
            task = Attempt(serial, int(pending.stamp.session[-1]), int(pending.stamp.number),
                           float(pending.submitted), now, auto.stats["seeds"],
                           auto.stats["facets_nominated"], auto.stats["orphaned"])
            for source in ("scheduled", "fresh_retries", "scene_wake", "refresh"):
                if auto.stats[source] > self._triggers[source]:
                    task.trigger = source
                self._triggers[source] = auto.stats[source]
            self.active, self._stop = task, pending.stop
            self.attempts.append(task)
            trace, clock = pending.trace, self.clock
            job.add_done_callback(lambda future: task.completion(future, clock, trace))
        restart = auto.stats["restart_drain"]
        checks = auto.stats["preview_owns_motion_check"]
        if pending is not None:
            gate = "pending"
        elif auto.live is not None:
            gate = "challenge"
        elif ring_length < 8:
            gate = "short_ring"
        elif auto.hold_search or restart > self._restart:
            gate = "window_guard"
        elif checks > self._preview_checks:
            gate = "preview"
        elif auto.retry > now:
            gate = "cooldown"
        elif auto.preview is not None:
            gate = "preview"
        else:
            gate = "unresolved"
        self._restart = restart
        self._preview_checks = checks
        failed = solid.get("state") in ("unavailable", "lost")
        self.samples[generation, number] = Sample(
            now, gate, float(auto.retry), _reason(solid.get("reason")) if failed else None)

    def annotate(self, rows, frames, decisions):
        """No effect on the original isolation, origin or release verdicts."""
        counts, failures, outcomes, refusals = Counter(), Counter(), Counter(), Counter()
        for row in rows:
            detail = self._gap(row, frames, decisions)
            row["initialization"] = detail
            counts[detail["coverage"]] += 1
            failures.update(detail.get("cold_failures", {}))
            outcomes.update(detail.get("current_outcomes", {}))
            refusals.update(detail.get("current_worker_refusals", {}))
        return dict(version=1, coverage=dict(counts), cold_failures=dict(failures),
                    current_outcomes=dict(outcomes), current_worker_refusals=dict(refusals),
                    cold_failures_only_collected_rejections=True,
                    decision_failure_states=["unavailable", "lost"],
                    clock_hz=self.clock_hz, times_relative_to_first_new_rx=True,
                    first_eight_and_jobs_can_overlap=True, stage_times_are_nonadditive=True,
                    callback_to_collection_is_lower_bound=True, launch_is_process_start=True,
                    collection_is_advance_marker=True, absent_time_is_upper_bound=True,
                    gate_durations_are_sampled=True, cpu_time_measured=False)

    def _gap(self, row, frames, decisions):
        if not row.get("isolated"):
            return dict(coverage="not_isolated")
        start, stop, gen = row["first_new"], row["stop"], row["new_gen"]
        n = ((stop-start) & MASK)+1
        ids = [(start+i) & MASK for i in range(n)]
        first, end = frames[start][1], decisions[stop][1]
        samples = [self.samples[gen, k] for k in ids if (gen, k) in self.samples]
        if not samples or end < first or any(a.at > b.at for a, b in zip(samples, samples[1:])):
            return dict(coverage="missing_or_nonmonotonic_observations")
        origin = row.get("origin")
        seed = frames[origin["first"]][1] if origin else None
        jobs = [a for a in self.attempts if a.seen <= end and
                (a.collected if a.collected is not None else
                 a.absent if a.absent is not None else math.inf) >= first]
        eligible = {"live":"installed", "facets":"preview_only"}
        winner = [a for a in jobs if origin and a.generation == gen
                  and a.end_id == origin["seed_end"] and a.absent is not None
                  and a.absent <= end and a.decision == eligible.get(origin["kind"])]
        chosen = winner[0] if len(winner) == 1 else None
        events, spans = [], []
        rejected = Counter()
        for task in jobs:
            item = _describe(task, chosen, gen, first, end, frames, self.clock_hz, spans)
            events.append(item)
            if (item["scope"] == "current" and item["decision"] == "rejected"
                    and item["worker"] == "refused"):
                rejected[item["failure"]] += 1
        # Receipt (host) intervals are independent of 27 MHz exposure intervals.
        eighth = frames[ids[7]][1] if n >= 8 else None
        result = dict(coverage="observed" if chosen else
                      ("no_matched_attempt" if origin else "no_verified_origin"),
                      total_ms=_ms(end-first), observed_decisions=len(samples),
                      sensor_span_ms=_sensor(frames, start, stop, self.clock_hz),
                      first_eight_rx_ms=_stamp(eighth, first),
                      first_eight_sensor_ms=_sensor(frames, start, ids[7], self.clock_hz)
                      if n >= 8 else None,
                      attempts=events, cold_failures=dict(rejected),
                      current_outcomes=dict(Counter(e["decision"] for e in events
                                                    if e["scope"] == "current")),
                      current_worker_refusals=dict(Counter(e["failure"] for e in events
                                                           if e["scope"] == "current"
                                                           and e["worker"] == "refused")),
                      prior_job_bounds=sum(e["scope"] == "prior" for e in events),
                      decision_failures=dict(Counter(s.rejection for s in samples if s.rejection)),
                      gate_counts=dict(Counter(s.gate for s in samples)))
        if origin:
            last_seed = frames[origin["seed_end"]][1]
            result["before_seed_sensor_ms"] = _sensor(frames, start, origin["first"], self.clock_hz)
            result["successful_eight_rx_ms"] = _ms(last_seed-seed)
            result["successful_eight_sensor_ms"] = _sensor(
                frames, origin["first"], origin["seed_end"], self.clock_hz)
            result["before_seed"] = _partition(first, seed, eighth, spans, samples)
            result["successful_eight_overlapping_job_bounds_ms"] = _partition(
                seed, last_seed, last_seed, spans, samples)["first_eight_overlapping_job_bounds_ms"]
            if chosen is not None:
                vote = decisions[origin["challenges"][0]][1]
                result["seed_end_rx_to_launch_marker_ms"] = _ms(chosen.launch-last_seed)
                result["collection_marker_to_first_vote_ms"] = (
                    _ms(vote-chosen.collected)
                    if chosen.collected is not None and chosen.collected <= vote else None)
        result["through_decision"] = _partition(first, end, eighth, spans, samples)
        return result


def _sensor(frames, start, finish, clock_hz):
    return _ms(((frames[finish][2]-frames[start][2]) & TICK_MASK)/clock_hz)


def _describe(a, chosen, generation, first, end, frames, clock_hz, spans):
    """Use observation bounds. A result completed after this window is censored."""
    current = a.generation == generation
    collected = a.collected if a.collected is not None and a.collected <= end else None
    absent = a.absent if a.absent is not None and a.absent <= end else None
    retired = a.observed if a.observed is not None and a.observed <= end else None
    cancel = a.requested if a.requested is not None and a.requested <= end else None
    done = a.finished if a.finished is not None and a.finished <= end else None
    decision = a.decision if collected is not None or absent is not None else "uncollected"
    worker_seen = done is not None
    role = ("prior" if not current else "successful" if a is chosen else
            "failed" if decision == "rejected" else "discarded" if decision == "discarded"
            else "other")
    until = collected if collected is not None else absent if absent is not None else end
    # A callback can run after _advance has already collected the result.
    # In that race there is no positive observed ready interval.
    ready = max(0., collected-done) if done is not None and collected is not None else None
    cut = min(done, until) if done is not None else until
    if retired is not None and a.launch <= retired < cut:
        spans.append((a.launch, retired, role+"_launch_to_stop_checkpoint"))
        spans.append((retired, cut, role+"_checkpoint_to_completion_bound"))
    else:
        spans.append((a.launch, cut, role+"_launch_to_completion_bound"))
    if until > cut:
        label = ("ready_to_collection" if collected is not None else
                 "collection_unobserved" if absent is not None else "ready_uncollected")
        spans.append((cut, until, role+"_"+label))
    out = dict(scope="current" if current else "prior", successful_seed=a is chosen,
               launch_trigger=a.trigger,
               decision=decision, worker=a.worker if worker_seen else "unobserved",
               failure=a.failure if worker_seen else None, policy=a.policy if worker_seen else None,
               launch_marker_ms=_stamp(a.launch, first), first_seen_ms=_stamp(a.seen, first),
               completion_seen_ms=_stamp(done, first), collection_ms=_stamp(collected, first),
               no_longer_pending_seen_ms=_stamp(absent, first),
               ready_to_collection_min_ms=None if ready is None else _ms(ready),
               stop_requested_ms=_stamp(cancel, first), stop_observed_ms=_stamp(retired, first),
               initialize_elapsed_ms=a.duration_ms if worker_seen else None,
               stages_ms=a.stages if worker_seen else {})
    if current:
        ids = [(a.end_id-j) & MASK for j in range(7, -1, -1)]
        if all(k in frames and frames[k][0] == generation for k in ids):
            t0, t7 = frames[ids[0]][1], frames[ids[-1]][1]
            out.update(window_first_rx_ms=_stamp(t0, first), window_last_rx_ms=_stamp(t7, first),
                       window_rx_span_ms=_ms(t7-t0),
                       window_sensor_span_ms=_sensor(frames, ids[0], ids[-1], clock_hz))
    return out


def _partition(start, end, eighth, spans, samples):
    """Disjoint host wall accounting. Controller hints only fill uncovered time.

    Simultaneous marker intervals are not charged to two jobs. Between
    decisions hold the last sampled gate, capped at the known retry deadline.
    This labels time, not a causal delay estimate or a claim that the
    controller could not have been woken earlier.
    """
    jobs = [(max(start, a), min(end, b), kind) for a, b, kind in spans
            if min(end, b) > max(start, a)]
    edges = {start, end}
    for a, b, _ in jobs:
        edges.update((a, b))
    initial = min(eighth, end) if eighth is not None else end
    edges.add(initial)
    for s in samples:
        if start <= s.at < end:
            edges.add(s.at)
            if s.gate == "cooldown" and s.at < s.retry < end:
                edges.add(s.retry)
    points = sorted(edges)
    cursor = 0
    hint = None
    buckets = Counter()
    overlap = 0.
    for lo, hi in zip(points, points[1:]):
        while cursor < len(samples) and samples[cursor].at <= lo:
            hint = samples[cursor]
            cursor += 1
        active = [kind for a, b, kind in jobs if a <= lo < b]
        if active:
            key = active[0] if len(active)==1 else "transition_overlap"
            if lo < initial:
                overlap += hi-lo
        elif lo < initial:
            key = "first_eight_rx_only"
        elif (hint is None or hint.gate in ("pending", "short_ring", "unresolved")
              or (hint.gate == "cooldown" and lo >= hint.retry)):
            key = "unattributed"
        else:
            key = hint.gate+"_sampled"
        buckets[key] += hi-lo
    return dict(span_ms=_ms(end-start), exclusive_ms={k:_ms(v) for k, v in buckets.items()},
                first_eight_overlapping_job_bounds_ms=_ms(overlap))
