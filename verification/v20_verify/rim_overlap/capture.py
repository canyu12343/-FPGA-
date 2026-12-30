"""Private sequential adapter for the frozen two_walls arm, no global hooks."""
from hashlib import sha256
from time import perf_counter_ns as clock
import unittest

import predict_pairs as p
from geometry_v11.v20.reentry import rim_native
from geometry_v11.v20.reentry.rim_native import angles, scans


def guard(ok, message):
    # The solver treats ValueError as geometric refusal. Instrumentation
    # failures must escape its handlers, even on an already-rejected window.
    if not ok:
        raise RuntimeError(message)


def compare(control, measured):
    try:
        p.exact(unittest.TestCase(), control, measured)
    except AssertionError:
        raise RuntimeError("changed_candidates_or_checkpoints") from None


class TimedRim:
    """Observe installed native generation and the unmodified original evaluator.

    Replicate only the provider assembly and the small fit_rows loop, so
    rejected rows are timed too. Both real, untouched paths are replayed
    separately and checked against this observer before the original join.
    """
    def __init__(self, worker):
        self.worker = worker
        self.rows = []
        self.ready = self.end_fit = None

    def nominate(self, chart, q, valid, eyes, kernels, check):
        lib = self.worker.lib
        columns = scans.accumulate(chart, q, valid)
        optical = scans.Scans(lib, chart, eyes)
        search = angles.Search(chart, optical, kernels.strip_boundary)
        rows = iter(rim_native._candidates(chart, columns, search, check))
        hits = []
        self.ready = self.end_fit = clock()
        while True:
            try:
                row = next(rows)
            except StopIteration:
                return hits
            check("side_fit")
            start = clock()
            reason = None
            try:
                hits.append(p.pn.bootstrap.evaluate(chart, q, valid, eyes, columns, row))
            except p.measure.NUMERIC as exc:
                reason = str(exc)[:90] or "refused"
            end = clock()
            self.rows.append(dict(index=len(self.rows), next_ns=start-self.end_fit,
                                  evaluate_ns=end-start, reason=reason))
            self.end_fit = end

    def run(self, arguments):
        start = clock()
        try:
            hits = p.pn._compute(*arguments, rim=self)
            reason = None
        except p.measure.NUMERIC as exc:
            reason = str(exc)[:90] or "refused"
            hits = dict(reason=reason)
        end = clock()
        guard(self.ready is not None or reason is not None, "missing_native_provider")
        prep = (self.ready or end)-start
        tail = end-(self.end_fit or end)
        accepted = sum(row["reason"] is None for row in self.rows)
        guard(reason is not None or accepted == len(hits), "wrong_fit_count")
        status = ("prepare_refused" if self.ready is None else
                  "generator_refused" if reason is not None else
                  "no_rows" if not self.rows else
                  "all_fits_refused" if not accepted else "nominated")
        return hits, dict(prepare_ns=prep, tail_ns=tail, total_ns=end-start,
                          rows=self.rows, fits_ok=accepted, status=status, reason=reason)


class Compare(p.Compare):
    """The historical control alone proceeds to witness, competition and review."""
    def search(self, chart, nominee, ev, frames, probes, options, checkpoint, trace):
        inputs = (*ev.observed, *ev.eyes)
        guard(not self.timing and trace.get("nomination_backend") == "native"
              and self.accelerated.accepts("rim", chart, inputs, self.kernels, True)
              and probes is not None and "extra" in options and "full_face" in options,
              "unexpected_development_arm")
        worker = self.accelerated.lib
        args = "rim", chart, inputs, self.kernels, True
        records, elapsed = {}, {}
        # Keep the original replay's alternating control/product order, then
        # collect the instrumented pass with both unmodified comparators warm.
        for use_product in (self.new_first, not self.new_first):
            calls = []
            method = self.accelerated.compute if use_product else p.pn._compute
            result, ms = p.timed(lambda: method(*args, calls.append))
            records[use_product] = result, calls
            elapsed[use_product] = ms
        compare(records[False], records[True])
        events = []
        observed, rim = TimedRim(worker).run((*args, events.append))
        compare(records[True], (observed, events))
        hits = records[False][0]
        self.timing.update(exact=True, checks=len(events), original_ms=elapsed[False],
                           fast_ms=elapsed[True], first="fast" if self.new_first else "original",
                           candidates=len(hits) if isinstance(hits, list) else -1,
                           event_sha256=sha256(p.payload(events)).hexdigest())
        intervals = self.timing["intervals"] = dict(rim=rim, combine_ns=None, primary_hits=None,
                                                     partition="partition" in options)

        def combine(primary):
            now = clock()
            guard(intervals["combine_ns"] is None, "duplicate_join")
            intervals.update(combine_ns=now-begin, primary_hits=len(primary))
            if isinstance(hits, dict):
                raise ValueError(hits["reason"])
            combined = primary + hits
            return options["partition"](combined) if "partition" in options else combined

        begin = clock()
        lid = p.pn._compute("lid", chart, inputs, self.kernels, True, checkpoint)
        intervals["lid_ns"] = clock()-begin
        intervals["lid_reason"] = lid.get("reason")
        begin = clock()
        sides = p.pn.solve.shot(lambda: p.pn.track_seed.pairs(
            nominee, ev, frames, probes=probes, checkpoint=checkpoint,
            partition=combine, full_face=options["full_face"]))
        intervals["primary_ns"] = clock()-begin
        intervals["sides_reason"] = sides.get("reason")
        return lid, sides
