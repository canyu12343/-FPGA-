"""Post-run decomposition of the one-slot replay clock. Never shifts a deadline."""
from collections import namedtuple
from math import isfinite


Stamp = namedtuple("Stamp", "seq due start ready arrived taken decision post track observer")
Flow = namedtuple("Flow", "post_over repaid start_gap read wake dispatch")
EPS = 1e-8  # Only for checking seconds reconstructed from millisecond differences.


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def net(d):
    return d.post_over - d.repaid + d.start_gap + d.read + d.wake + d.dispatch


def transition(a, b):
    """Disjoint contributions to the change in pickup delay between consecutive frames."""
    check(b.seq == a.seq + 1 and a.due < b.due and a.taken <= b.start + EPS
          and a.post <= b.taken + EPS and a.track <= b.track, "sequence_or_order")
    # Source can run under the previous handoff and before this exposure is due.
    # Neither interval is an additional delay. Only the uncovered suffix counts.
    edge = max(a.post, b.due)
    over = (a.post - a.taken) - (b.due - a.due)
    delta = Flow(max(0., over), min(a.taken - a.due, max(0., -over)),
                 max(0., b.start - edge),
                 max(0., b.ready - max(edge, b.start)),
                 max(0., b.arrived - max(edge, b.ready)),
                 max(0., b.taken - max(edge, b.arrived)))
    actual = (b.taken - b.due) - (a.taken - a.due)
    check(abs(actual - net(delta)) <= EPS, "pickup_balance")
    return delta


def stamps(doc):
    j, p = doc["journal"], doc["playback"]["pipeline"]
    n = len(j["posted_s"])
    check(p["max_ahead"] == 1 and len(j["wire_s"]) == n and len(j["observer_ms"]) == n,
          "missing_one_slot_clock")
    for i in range(n):
        start, arrival = j["wire_s"][i]
        seq, done = j["track_done"][i]
        check(seq == i + 1, "tracking_order")
        yield Stamp(seq, j["entered_s"] + i * p["period_s"], start,
                    start + p["preparation_ms"][i] / 1000., arrival,
                    arrival + p["queue_ms"][i] / 1000., j["decisions_s"][i],
                    j["posted_s"][i], done, j["observer_ms"][i] / 1000.)


def ms(t):
    return round(1000. * t, 4)


def detail(r):
    return dict(seq=r.seq, pickup_ms=ms(r.taken - r.due), observer_ms=ms(r.observer),
                other_to_decision_ms=ms(r.decision - r.taken - r.observer),
                after_decision_ms=ms(r.post - r.decision), handoff_ms=ms(r.post - r.taken),
                track_from_take_ms=ms(r.track - r.taken))


def budget(rows, period, late):
    """Use the original late set. No clock replay, extrapolated FPS or synthetic permits."""
    check(rows and isfinite(period) and period > 0., "clock")
    missed = []
    for r in rows:
        check(all(isfinite(t) for t in r) and r.start <= r.ready <= r.arrived + EPS
              and r.due <= r.arrived <= r.taken <= min(r.decision, r.track) + EPS
              and 0 <= r.observer <= r.decision - r.taken + EPS
              and r.decision <= r.post, "stage_order")
        if max(r.post, r.track) > r.due + period:
            missed.append(r.seq)
    check(missed == late, "deadline_mismatch")
    edges = []
    for a, b in zip(rows, rows[1:]):
        check(abs((b.due - a.due) - period) <= EPS, "period")
        edges.append(transition(a, b))
    peak = max(rows, key=lambda r: r.taken - r.due)
    totals = Flow(*(sum(getattr(e, k) for e in edges) for k in Flow._fields))
    check(abs((rows[-1].taken - rows[-1].due) - (rows[0].taken - rows[0].due)
              - net(totals)) <= EPS * len(rows), "range_balance")
    largest = {}
    for k in Flow._fields:
        value, seq = max(((getattr(e, k), rows[i+1].seq) for i, e in enumerate(edges)),
                         default=(0., None))
        largest[k] = [seq, ms(value)] if value > 0 else None
    # Motion has one FIFO worker but is not a prerequisite for the next take.
    # The remainder includes queue scheduling, so do not label it CPU time.
    waits = [(max(0., a.track - b.taken), b.seq) for a, b in zip(rows, rows[1:])]
    tail = [(b.track - max(a.track, b.taken), b.seq) for a, b in zip(rows, rows[1:])]
    def maximum(series):
        value, seq = max(series, default=(0., None))
        return [seq, ms(value)] if value > EPS else None

    # Attribute transition costs to the receiving frame, even for a previous post.
    return dict(first=detail(rows[0]), last=detail(rows[-1]), peak_pickup=detail(peak),
                worst_handoff=detail(max(rows, key=lambda r: r.post - r.taken)),
                late=len(late), track_only=sum(r.post <= r.due + period < r.track for r in rows),
                previous_track_pending=sum(v > EPS for v, _ in waits),
                largest_track_overlap_ms=maximum(waits), largest_track_tail_ms=maximum(tail),
                exposed_arrivals=sum(b.arrived > max(a.post, b.due)
                                     for a, b in zip(rows, rows[1:])),
                transitions_ms={k: ms(v) for k, v in totals._asdict().items()},
                largest_ms=largest)


def diagnose(doc):
    """Pass an already authenticated development receipt. Recheck its original gates."""
    from review_lane import receipt
    from windows import rows, summary

    check(doc["blind"] is False and doc["diagnostic_only"] is True and
          doc["rtl_continuous"] is False, "scope")
    acceptance = receipt(doc)
    audited = rows(doc, doc["receipts"])
    event = doc["hands_free"]["session"]["events"][2]
    begin, end = event["seal"] + 1, event["retired"]
    late = doc["receipts"]["complete"]["late"]
    frames = list(stamps(doc))
    period = doc["playback"]["pipeline"]["period_s"]
    check(1 < begin < end <= len(frames), "third_window")
    groups = {"all": (1, len(frames)), "third_active": (begin, end - 1),
              "after_release": (begin, len(frames))}
    longest = summary(audited[begin - 1:])["longest"]
    if longest:
        groups["longest_late_after_release"] = longest
    return dict(acceptance=acceptance, isolated=doc["host"].get("isolated", False),
                spans={k: budget(frames[a-1:b], period, [i for i in late if a <= i <= b])
                       for k, (a, b) in groups.items()})


if __name__ == "__main__":
    import sys
    from pathlib import Path

    root = Path(__file__).resolve().parents[1]
    sys.path[:0] = [str(root / "window_cost"), str(root / "geometry_lane")]
    from bounded import restrict, peak
    restrict()
    import json
    from hashlib import sha256

    if sys.argv[1:] == ["--published"]:
        from receipts import read, verify, SEALS
        doc = read("compact_run2")
        verify(doc, "compact_run2")
        digest = SEALS["compact_run2"]
    else:
        check(len(sys.argv) == 3 and sys.argv[1] == "--isolated-stdin", "usage")
        digest = sys.argv[2]
        raw = sys.stdin.buffer.read(512*1024 + 1)
        check(len(raw) <= 512*1024 and sha256(raw).hexdigest() == digest, "wrong_binding")
        doc = json.loads(raw)
        del raw
        check(doc["host"]["isolated"] is True, "not_isolated")
    result = diagnose(doc)
    result["sha256"] = digest
    print(json.dumps(result, sort_keys=True, allow_nan=False))
    print("peak_MiB", peak(), file=sys.stderr)
