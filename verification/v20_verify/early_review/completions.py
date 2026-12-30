"""Reconcile every LIVE deadline with asynchronous completion.

The pre-existing journal's entered_s is the first due time. Playback
starts one full period earlier. This is not a GUI or physical link test.
"""

from bisect import bisect_left, bisect_right
from math import isfinite, nextafter, inf
from pathlib import Path
import sys


def require(test, why):
    if not test:
        raise ValueError(why)


def minimum(events, length, window=10.0):
    """Fewest completions in any full, half-open sliding window."""
    require(length >= window > 0, "duration")
    latest = length - window
    times = sorted(events)
    require(all(0 <= t <= length for t in times), "event_clock")
    choices = [
        (bisect_left(times, lo + window) - bisect_left(times, lo), lo)
        for lo in (0.0, latest)
    ]
    # Only left edges that pass a completion can decrease the count. At
    # t+epsilon, a simultaneous new event at t+window enters as t leaves.
    choices += [
        (bisect_right(times, t + window) - bisect_right(times, t), nextafter(t, inf))
        for t in times
        if t < latest
    ]
    count, start = min(choices)
    return dict(count=count, start_s=start, seconds=window)


def stage(due, finish, period, origin):
    require(len(due) == len(finish), "missing_frame")
    require(all(isfinite(t) and t >= f for t, f in zip(finish, due)), "time_order")
    require(finish == sorted(finish), "out_of_order")
    late = [i + 1 for i, (f, t) in enumerate(zip(due, finish)) if t > f + period]
    ontime = [t - origin for f, t in zip(due, finish) if t <= f + period]
    length = finish[-1] - origin
    return dict(
        elapsed_s=length,
        on_time=len(ontime),
        total=len(due),
        late=late,
        on_time_hz=len(ontime) / length,
        worst_10s=minimum(ontime, length),
    )


def audit(data, *, n=605):
    require(
        data["synthetic"] is True
        and not data["physical"]
        and data["metric_authorized"] is False,
        "not_synthetic",
    )
    raw = data["journal"]
    first = raw["entered_s"]
    p = data["playback"]["pipeline"]
    dt = p["period_s"]
    require(
        isfinite(first) and 0 < dt < 1 and abs(dt * data["nominal_hz"] - 1) < 1e-9,
        "cadence",
    )
    origin = first - dt
    due = [first + i * dt for i in range(n)]
    numbers = list(range(1, n + 1))
    frames = data["decisions"]
    require([item[0] for item in frames] == numbers, "sequence")
    post, decision = raw["posted_s"], raw["decisions_s"]
    require(all(a >= b for a, b in zip(post, decision)), "post_before_decision")
    result = dict(
        decision=stage(due, decision, dt, origin), handoff=stage(due, post, dt, origin)
    )
    require(
        result["decision"]["late"] == p["missed_decisions"]
        and result["handoff"]["late"] == raw["late_posts"],
        "ledger",
    )
    require(
        abs(n / result["decision"]["elapsed_s"] - p["through_decision_hz"]) < 1.0e-6,
        "decision_rate",
    )
    done = raw["track_done"]
    require(
        data["hands_free"]["tracking_error"] is None
        and [k for k, t in done] == numbers,
        "unfinished_tracking",
    )
    tracker = [t for k, t in done]
    result["tracking"] = stage(due, tracker, dt, origin)
    final = [max(a, b) for a, b in zip(post, tracker)]
    total = result["complete"] = stage(due, final, dt, origin)
    proof = {}
    for k, chain, seen, deadline in raw["permits"]:
        require(
            1 <= k <= n
            and k not in proof
            and isfinite(deadline)
            and seen == tracker[k - 1]
            and seen <= deadline
            and chain,
            "tracking_receipt",
        )
        proof[k] = seen
    permitted = [k for k, a, _, _ in frames if a]
    linked = [k for k, _, a, _ in frames if a]
    require(
        permitted == data["permitted"]
        and linked == data["joint_permitted"]
        and set(linked) <= set(permitted)
        and linked == list(proof),
        "missing_permit",
    )
    for name, ids in (("single_or_linked", permitted), ("linked", linked)):
        ids = [k for k in ids if k not in total["late"]]
        result[name] = dict(
            count=len(ids),
            first=ids[0] if ids else None,
            last=ids[-1] if ids else None,
            ids=ids,
        )
    result["target_reached"] = (
        total["on_time_hz"] >= 40
        and total["worst_10s"]["count"] >= 400
        and result["linked"]["count"] > 0
        and data["comparison"]["identical"] is True
    )
    result["meaning"] = (
        "verified schedule, handoff and continuity, no compositing or physical wire"
    )
    return result


def main():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "in_motion"))
    from ledger import frozen, output, path
    import json

    label, seal = sys.argv[1:]
    data = frozen(path(output(label), "live.json"), seal)
    print(
        json.dumps(audit(data), sort_keys=True, allow_nan=False, separators=(",", ":"))
    )


if __name__ == "__main__":
    main()
