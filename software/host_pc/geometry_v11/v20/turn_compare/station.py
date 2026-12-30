"""Opt-in comparison on the registered VGA workstation. The base trigger still
owns the stream, reports, admission checks and the three-visit clock."""
from dataclasses import dataclass, replace
import secrets
from time import perf_counter

from ...panels import need
from ...studio import cadence, exposure_trigger
from . import evaluate, notice, Review


@dataclass(frozen=True, slots=True)
class _Miss:
    """No raw images, patches or dimensions from this view may enter the vote."""
    last: dict
    generation: int
    key: tuple
    exposures: frozenset


@dataclass(frozen=True)
class Context:
    token: str
    prior: tuple
    until: float
    count: int = 0
    refused: str = ""
    missed: object = None


class CompareTrigger(exposure_trigger.Trigger):
    modes = (*exposure_trigger.Trigger.modes, "compare", "compare-stop")

    def __init__(self, stream, *, timeout=7.5):
        super().__init__(stream, timeout=timeout)
        self._context = None
        self._pending = None

    def _purge(self):
        self._context = self._pending = None
        self.stream.turn_scope = None

    def status(self):
        with self.guard:
            s = super().status()
            if self._context is not None:
                if self._context.until <= perf_counter() or s["phase"] == "rejected":
                    self._purge()
            return s

    def close(self):
        with self.guard:
            self._purge()
        super().close()

    def start(self, mode, token=None):
        with self.guard:
            if mode == "compare-stop":
                c = self._context
                need(not self.closed and c and c.count and isinstance(token, str) and
                     token.isascii() and secrets.compare_digest(c.token, token), "expired_series")
                self._purge()
                self.series = None
                return {"stopped": True}
            need(not self.closed and self.state["phase"] != "running", "busy")
            now = perf_counter()
            if mode == "compare":
                need(cadence.speed(self.stream.geom) == 42 and not self.reference.active(),
                     "compare_live_only")
                if token == "aimed":
                    self._purge()
                    self.series = None
                    self._context = Context(token, (), now+180.)
                else:
                    c, s = self._context, self.series
                    need(c and s and c.until > now and s.until > now and s.target is not None and
                         c.count == len(s.visits) and c.count in (1, 2) and
                         isinstance(token, str) and token.isascii() and
                         secrets.compare_digest(c.token, token) and
                         secrets.compare_digest(s.token, token), "expired_series")
                self._pending = None
            else:
                if self._context is not None:
                    self.series = None
                self._purge()
            return super().start(mode, token)

    def _evaluate(self, mode, gen, frames, request):
        if mode != "compare":
            return super()._evaluate(mode, gen, frames, request)
        from ...studio import high_exposure
        handoff = []
        result = high_exposure.evaluate(self, "measure", gen, frames, request, comparison=handoff)
        report = result[0]
        with self.guard:
            context = self._context
            issued = self.series.target if self.series else None
        if context and report["outcome"] == "solid" and not self.abort.is_set():
            if context.refused:
                check = Review((), notice(context.refused, context.count+1))
            else:
                check = evaluate(context.prior, frames, report, self.stream.geom, gen,
                                 handoff=handoff, issued=issued, missed=context.missed)
            with self.guard:
                if self._context is context and not self.closed and not self.abort.is_set():
                    self._pending = request, context, check
        return result

    def keep(self, request, token, *, view_axis=None):
        with self.guard:
            context, pending = self._context, self._pending
            if context is None or not pending:
                need(context is None and self.state.get("mode") != "compare", "expired_series")
                return super().keep(request, token, view_axis=view_axis)
            issued = self.series.target if self.series else None
            if view_axis is not None:
                need(issued and context.count==1 and len(self.series.visits)==1,
                     "view_axis_requires_second")
            stored, owner, check = pending
            need(not self.closed and stored == request and owner is context and
                 isinstance(token, str) and token.isascii() and
                 secrets.compare_digest(context.token, token) and
                 context.until > perf_counter(), "expired_series")
            # Do not advance our chain until the original admission, orientation,
            # profile, generation, view novelty and token checks have succeeded.
            kind = check.decision["kind"]
            if kind in ("print_retry_replay", "print_conflict"):
                self._purge()
                self.series = None
                raise ValueError(kind)
            before = self.series
            receipt = super().keep(request, token)
            if kind == "print_gap":
                # All admission checks have passed. Keep the original A token
                # and expiry. Never expose the proposed B or C target.
                self.series = before
                self._pending = None
                if context.missed is not None:
                    self._purge()
                    self.series = None
                    raise ValueError("print_gap_twice")
                need(context.count == 1 and len(check.observations) == 2 and
                     len(context.prior) == 1 and before and len(before.visits) == 1 and
                     check.observations[0] is context.prior[0] and
                     receipt["total"] == 2 and receipt.get("feedback") is True and
                     check.decision["count"] == 2, "invalid_print_retry")
                lost = check.observations[-1]
                need(lost.visit.last["id"] == receipt["frames"][-1] and
                     len(lost.descriptor.exposures) == 16, "invalid_print_retry")
                stamp = _Miss(dict(lost.visit.last), lost.visit.generation, lost.visit.key,
                              frozenset(lost.descriptor.exposures))
                self._context = replace(context, missed=stamp)
                return dict(phase="retake", reason=kind, total=1, request=request,
                            retained=receipt["frames"][0], discarded=receipt["frames"][-1],
                            crc=lost.visit.last["crc"], repeat_only=True, metric_authorized=False,
                            accuracy_verified=False)
            self._purge()
            n = receipt["total"]
            if (receipt.get("feedback") is not True or n != context.count+1 or
                    check.decision["count"] != n or receipt.get("accuracy_verified") is not False):
                return receipt
            decision = check.decision
            if n < 3:
                if check.target is not None:
                    # Update the server's admission rule and the user's
                    # instruction together, only after a full admission.
                    self.series = replace(self.series, target=check.target)
                    receipt["next_view"] = check.target.receipt()
                    if view_axis and n==2 and len(check.observations)==2:
                        from ..aimed.priority import refocus
                        # Same VGA camera profile already checked by Visit.after.
                        names=("fx","fy","cx","cy","baseline_mm","d_cx")
                        cam=dict(zip(names,self.series.visits[-1].key,strict=True))
                        self.series,receipt=refocus(self.series,receipt,cam,issued,
                                                    view_axis,printed=True)
                failure = "" if len(check.observations) == n else decision["kind"]
                self._context = Context(receipt["next"], check.observations,
                                        min(context.until, self.series.until), n, failure, context.missed)
                self.stream.turn_scope = self.series.visits[-1].generation, self._context.until
            else:
                summary = receipt["summary"]
                # Never endorse a diagnostic attached to a different set
                # of spans, even if its three frame identifiers are valid.
                if (not summary.get("ok") or not summary.get("show_model") or
                        (decision["kind"] == "compared" and
                         (decision["method"] != "median" or
                          decision["mm"] != summary["median_mm"]))):
                    decision = notice("base_conflict", n)
            return dict(receipt, turn_comparison=dict(decision, frames=list(receipt["frames"])))
