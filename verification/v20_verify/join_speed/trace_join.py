"""Observe one real Channel.search in place, without patching solver globals."""
from time import perf_counter_ns
from types import SimpleNamespace


def _ms(ns):
    return round(ns/1.e6, 4)


class Timed:
    """Pass in place of parallel=channel in a private, otherwise unchanged solve.

    All times are owner-thread elapsed time. The auxiliary workers' numbers
    use their own clocks and overlap the owner's intervals.
    """
    def __init__(self, channel):
        self.channel = channel
        self.last = None

    def search(self, chart, nominee, ev, frames, probes, options, checkpoint, trace):
        if probes is None or "extra" not in options or "full_face" not in options:
            return self.channel.search(chart, nominee, ev, frames, probes, options, checkpoint, trace)
        begin = perf_counter_ns()
        intervals = {}
        fits, checks = [], []
        marks = {}
        report = self.last = {"status": "interrupted"}
        pending = None

        def measure(name, fn):
            def invoke(*args, **kwargs):
                t = perf_counter_ns()
                try:
                    return fn(*args, **kwargs)
                finally:
                    intervals[name] = _ms(perf_counter_ns()-t)
            return invoke

        def tick(stage):
            nonlocal pending
            now = perf_counter_ns()
            if stage in ("side_fit", "join_rim") and pending is not None:
                fits.append(_ms(now-pending))
                pending = None
            checks.append(stage)
            checkpoint(stage)
            after = perf_counter_ns()
            if stage == "side_fit":
                pending = after
            elif stage in ("join_rim", "lid"):
                marks[stage] = after
            elif stage == "witness":
                marks.setdefault("witness", after)

        def partition(rows):
            # Reached only once receive(0) has supplied the actual ordered list.
            marks["joined"] = perf_counter_ns()
            report["merged_count"] = len(rows)
            try:
                return options["partition"](rows) if "partition" in options else rows
            finally:
                marks["partitioned"] = perf_counter_ns()

        local = dict(options, partition=partition)
        if options["full_face"] is not None:
            local["full_face"] = measure("dense_fold_ms", options["full_face"])
        wrapped = SimpleNamespace(accumulate=measure("columns_ms", probes.accumulate),
                                  hypotheses=measure("hypotheses_ms", probes.hypotheses))
        try:
            out = self.channel.search(chart, nominee, ev, frames, wrapped, local, tick, trace)
            report["status"] = "returned"
            return out
        finally:
            end = perf_counter_ns()
            for name in ("join_rim", "joined", "partitioned", "witness", "lid"):
                if name in marks:
                    report[name+"_at_ms"] = _ms(marks[name]-begin)
            for earlier, later, key in (("join_rim", "joined", "wait_and_merge_ms"),
                                        ("joined", "partitioned", "partition_ms"),
                                        ("partitioned", "lid", "witness_to_lid_ms")):
                if earlier in marks and later in marks:
                    report[key] = _ms(marks[later]-marks[earlier])
            report.update(intervals, total_ms=_ms(end-begin), completed_fits_ms=fits,
                          attempted_fits=checks.count("side_fit"), witness_checks=checks.count("witness"))
            for key in ("parallel_copy_ms", "parallel_rim_ms", "parallel_lid_ms", "parallel_elapsed_ms"):
                if key in trace:
                    report[key] = trace[key]
