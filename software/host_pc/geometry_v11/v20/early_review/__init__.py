"""Opt-in 8+3 diagnostic receiver with a caller-supplied finite-difference solver.

The LIVE selector, history schedule and current-frame checks remain with Session.
Only the serial geometry worker may call add/solve. A cut revokes all generations.
"""

from contextlib import contextmanager
from copy import deepcopy
from dataclasses import replace
from time import perf_counter

from .. import floor_shift, hd, review_once, still_fast, trackproof as tp
from ..requested.book import CaptureBook
from ...panels import need

__all__ = ["EarlyBook"]


def _elapsed(start, end):
    return (end - start) * 1000.0


class EarlyBook(CaptureBook):
    """One book owns one source, its immutable tails and at most three proofs."""

    def __init__(
        self,
        profile,
        cam,
        source,
        grid_sha,
        *,
        engine,
        packed=False,
        parallel_identity=False,
        fast_review=False,
    ):
        need(
            callable(getattr(engine, "prepare", None))
            and callable(getattr(engine, "freeze", None)),
            "invalid_engine",
        )
        need(type(parallel_identity) is bool, "invalid_identity_mode")
        need(type(fast_review) is bool, "invalid_review_mode")
        self._fast_review = fast_review
        self._reviewer_name = "fast_seal" if fast_review else "review_once"
        # CaptureBook validates the profile, camera and binding and connects
        # to the prebuilt checked reader only when explicitly requested.
        super().__init__(profile, cam, source=source, grid_sha=grid_sha, packed=packed)
        self.engine = engine
        self.parallel_identity = parallel_identity
        self._stops = []
        self._joint = None

    def timings(self):
        """Scalar snapshots use the same perf_counter clock as Angles._run."""
        with self.guard:
            return deepcopy(
                dict(
                    clock="perf_counter",
                    packed=self.packed,
                    binding_sha=self.header["binding_sha"],
                    parallel_identity=self.parallel_identity,
                    reviewer=self._reviewer_name,
                    visits=self._stops,
                    joint=self._joint,
                    abort=self.abort,
                )
            )

    @contextmanager
    def _transaction(self):
        """A failed worker cannot leave an eligible prefix to be retried."""
        try:
            yield
        except tp._REJECT as exc:
            self.cut(exc)
            raise ValueError(str(exc)) from exc
        except BaseException:
            self.cut("worker_interrupted")
            raise

    def _admit(self, burst, marks, tail, record, native_crc, live_crc, timing):
        with self.guard:
            need(not self.abort, "cut")
            previous = tuple(row[0] for row in self.visits)
        need(len(previous) < 3, "too_many")
        visit = tp.bind(
            self.profile,
            tuple(burst),
            tuple(marks),
            tuple(tail),
            deepcopy(record),
            previous,
            packed=self.packed,
        )
        bound = perf_counter()
        self._checkpoint()
        verified = tp._reference(visit, native_crc, live_crc, True)
        stamp = tp._visit(self.header, visit, self.detector, verified)
        with self.guard:
            i = len(previous)
            need(
                not self.abort
                and visit.generation == i + 1
                and i < len(self.windows)
                and self.windows[i][0] == visit.stamps[0].seq,
                "unverified_window",
            )
            stationary = self.windows[i][1]
        admitted = perf_counter()
        timing.update(
            generation=visit.generation,
            first=visit.stamps[0].seq,
            released_s=visit.released_s,
            bound_s=bound,
            admitted_s=admitted,
            bind_ms=_elapsed(timing["start_s"], bound),
            verify_ms=_elapsed(bound, admitted),
            admission_ms=_elapsed(timing["start_s"], admitted),
        )
        return visit, stamp, stationary

    def _observe(self, images, timing):
        # No LIVE input or prior verdict is supplied to the preparer.
        prepared = self.engine.prepare(images[:8], self.cam)
        done = perf_counter()
        self._checkpoint()
        final = images[8:]
        original = review_once.Original(prepared.initial, self.cam, final)
        independent = original.proof()
        checked = perf_counter()
        timing.update(
            prepared_s=done,
            reviewed_s=checked,
            prepare_ms=_elapsed(timing["admitted_s"], done),
            independent_ms=_elapsed(done, checked),
        )
        visible = bool(prepared.ordinary and independent["strict"])
        result = dict(
            tp._FLAGS,
            eligible=visible,
            model=prepared.initial if visible else None,
            reason=independent["reason"] if prepared.ordinary else prepared.reason,
            window=independent["original"],
        )
        return prepared, final, original, result

    def add(self, burst, marks, tail, *, record, native_crc, live_crc):
        with self.serial:
            timing = dict(start_s=perf_counter())
            with self._transaction():
                visit, stamp, stable = self._admit(
                    burst, marks, tail, record, native_crc, live_crc, timing
                )
                receipt = replace(visit, images=())
                if stable:
                    seed, final, original, reply = self._observe(visit.images, timing)
                else:
                    seed, final, original, reply = (
                        None,
                        (),
                        None,
                        tp._failed("moving_stop"),
                    )
                del visit
                fit = _elapsed(timing["admitted_s"], perf_counter()) if stable else 0.0
                reply.update(
                    stop=receipt.generation,
                    evidence=stamp,
                    admission_ms=timing["admission_ms"],
                    fit_ms=fit,
                )
                returned = deepcopy(reply)
                with self.guard:
                    need(not self.abort, "cancelled")
                    self.visits.append((receipt, seed, final, stamp))
                    if original is not None:
                        self._originals.append(original)
                    # A later stop may have moved while the worker was busy.
                    # Keep all receipt hashes even if no joint can survive.
                    if any(not ok for _, ok in self.windows):
                        self._retire_arrays()
                    end = perf_counter()
                    last = timing.get("reviewed_s", timing["admitted_s"])
                    timing.update(
                        stationary=stable,
                        eligible=bool(returned.get("eligible")),
                        visit_sha=stamp["visit_sha"],
                        reason=returned["reason"],
                        fit_ms=fit,
                        end_s=end,
                        total_ms=_elapsed(timing["start_s"], end),
                        finalize_ms=_elapsed(last, end),
                    )
                    self._stops.append(timing)
                return returned

    def _seal(self, timing):
        # Called with the serial lock. Keep references local to this function
        # so the fitted observations die before the independent tail review.
        with self.guard:
            need(not self.abort, "cancelled")
            rows = tuple(self.visits)
            originals = tuple(self._originals)
        need(len(rows) == len(originals) == 3, "missing_originals")
        visits = [v[1] for v in rows]
        plan = self.engine.freeze(visits, confirmed=True, same_support=True)
        self._checkpoint()
        diagnostic = (
            floor_shift.before_release(plan, visits)
            if self.engine is still_fast
            else None
        )
        frozen = perf_counter()
        held = [[(f["disp_q"], f["conf"]) for f in v[2]] for v in rows]
        stamps = [v[3]["visit_sha"] for v in rows]
        with self.guard:
            need(not self.abort, "cancelled")
            self._retire_arrays()
        timing.update(frozen_s=frozen, freeze_ms=_elapsed(timing["start_s"], frozen))
        return plan, held, originals, stamps, diagnostic

    def _review(self, timing):
        plan, held, originals, stamps, diagnostic = self._seal(timing)
        retired = perf_counter()
        self._checkpoint()
        if self._fast_review:
            from .. import fast_seal

            stats = {}
            result = fast_seal.review(plan, held, independent=True, originals=originals, stats=stats)
            timing["review_counts"] = stats
        else:
            result = review_once.review(plan, held, independent=True, originals=originals)
        reviewed = perf_counter()
        del originals, held
        self._checkpoint()
        hint = floor_shift.guidance(diagnostic, result)
        if hint is not None:
            result["retake"] = hint
        proof = dict(
            self.header,
            visit_sha=stamps,
            plan=plan.digest,
            solver=self.detector,
            linearization="finite_difference",
            packed=self.packed,
            parallel_identity=self.parallel_identity,
            batched_difference=getattr(self.engine, "batched", False) is True,
            ordered_seed_rows=getattr(self.engine, "ordered", False) is True,
            reviewer=self._reviewer_name,
            hypothesis_only=True,
        )
        timing.update(
            retired_s=retired,
            reviewed_s=reviewed,
            retire_ms=_elapsed(timing["frozen_s"], retired),
            review_ms=_elapsed(retired, reviewed),
        )
        result.update(
            evidence=dict(proof, series_sha=tp.digest(proof)),
            current=False,
            eligible=bool(result["accepted"]),
            eligibility_reason=result["reason"],
            prepare_joint_ms=timing["freeze_ms"],
            check_joint_ms=_elapsed(timing["frozen_s"], perf_counter()),
            solve_ms=_elapsed(timing["start_s"], perf_counter()),
        )
        return hd._plain(result)

    def solve(self, mode, *, confirmed=False, same_support=False):
        with self.serial:
            with self.guard:
                need(
                    not self.abort
                    and mode == "extent"
                    and confirmed is True
                    and same_support is True,
                    "explicit_diagnostic_required",
                )
                need(len(self.visits) == 3, "three_stops")
                if self.outcome is not None:
                    return deepcopy(self.outcome)
                if any(row[1] is None for row in self.visits):
                    self._retire_arrays()
                    return tp._refusal("moving_stop")
            timing = dict(start_s=perf_counter())
            with self._transaction():
                result = self._review(timing)
                returned = deepcopy(result)
                with self.guard:
                    need(not self.abort, "cancelled")
                    self.outcome = result
                    end = perf_counter()
                    timing.update(
                        end_s=end,
                        total_ms=_elapsed(timing["start_s"], end),
                        series_sha=result["evidence"]["series_sha"],
                        plan=result["evidence"]["plan"],
                        accepted=result["accepted"],
                        reason=result["reason"],
                        finalize_ms=_elapsed(timing["reviewed_s"], end),
                    )
                    self._joint = timing
                return returned
