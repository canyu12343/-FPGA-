"""Integer service times. No solver, wall clock, threads, or input loader."""

POLICIES = ("serial", "prefetch", "lend", "both")


def _ns(value):
    if type(value) is not int or value < 0:
        raise ValueError("invalid_duration")
    return value


def simulate(rim, lid_ns, policy):
    """Original producer, <=1 queued row, <=1 fit per enabled evaluator.

    The owner either fits locally or feeds a dedicated evaluator. In lend
    modes the lid worker can take an intact fit after returning its result.
    No decision depends on a future row, its cost or its eventual verdict.
    """
    if policy not in POLICIES or len(rim["rows"]) > 12:
        raise ValueError("unsupported_schedule")
    prefetch = policy in ("prefetch", "both")
    lend = policy in ("lend", "both")
    producer = _ns(rim["prepare_ns"])
    fitter, helper, loans = 0, _ns(lid_ns), 0
    issued = []
    for i, row in enumerate(rim["rows"]):
        if row["index"] != i:
            raise ValueError("changed_order")
        ready = producer + _ns(row["next_ns"])
        if prefetch:
            # Prefer our own evaluator on ties. Wait with the single ready
            # row only while *all* enabled evaluators are occupied.
            start = max(ready, min(fitter, helper) if lend else fitter)
            lane = "fit" if fitter <= start else "lid"
        else:
            # A busy lid must never stall the ordinary serial owner.
            start = ready
            lane = "lid" if lend and helper <= ready else "rim"
        finish = start + _ns(row["evaluate_ns"])
        if lane == "lid":
            helper = finish
            loans += 1
        elif lane == "fit":
            fitter = finish
        producer = finish if lane == "rim" else start
        issued.append((i, lane, ready, start, finish))
    # The final next() may scan additional modes before reporting exhaustion.
    # It too can overlap the previous fit after a handoff.
    exhausted = producer + _ns(rim["tail_ns"])
    done = max(exhausted, fitter, helper if loans else 0)
    return dict(rim_ns=done, tail_done_ns=exhausted, loans=loans, issued=issued)


def _capacity(work, second):
    """Time to finish divisible work with a second worker available at second."""
    return min(work, (work+second+1)//2)


def lower_bound(rim, lid, policy, observed):
    """Optimistic relaxation only, never consulted by the causal dispatcher."""
    if policy in ("serial", "prefetch") or not rim["rows"]:
        return observed
    produced = longest = rim["prepare_ns"]
    work = 0
    for row in rim["rows"]:
        produced += row["next_ns"]
        work += row["evaluate_ns"]
        longest = max(longest, produced+row["evaluate_ns"])
    generation = produced+rim["tail_ns"]
    # The owner must generate in order. Even a free helper cannot evaluate
    # a row before its generation, or enter the rim lane before finishing lid.
    first = rim["prepare_ns"]+rim["rows"][0]["next_ns"]
    if policy == "lend":
        capacity = _capacity(generation+work, max(lid, first))
    else:
        capacity = first + _capacity(work, max(0, lid-first))
    return max(generation, longest, capacity)


def project(trace):
    """Independent starts. combine waits for rim; only then can witnesses run."""
    lid = _ns(trace["lid_ns"])
    main = _ns(trace["primary_ns"])
    combine = trace["combine_ns"]
    if combine is not None and _ns(combine) > main:
        raise ValueError("combine_after_return")
    result = {}
    for mode in POLICIES:
        run = simulate(trace["rim"], lid, mode)
        rim = run["rim_ns"]
        if mode == "serial" and rim != _ns(trace["rim"]["total_ns"]):
            raise ValueError("unaccounted_rim_interval")
        def span_for(done):
            # A primary rejection before combine still drains both helpers.
            return max(main, done, lid) if combine is None else max(main+max(0, done-combine), lid)
        wait = None if combine is None else max(0, rim-combine)
        span = span_for(rim)
        floor = lower_bound(trace["rim"], lid, mode, rim)
        if floor > rim:
            raise ValueError("infeasible_schedule")
        baseline = result.get("serial", {}).get("span_ns", span)
        result[mode] = dict(rim_ns=rim, span_ns=span, main_wait_ns=wait,
                            gain_ns=baseline-span, gain_ceiling_ns=baseline-span_for(floor),
                            loans=run["loans"])
    return result
