"""Chronology of an observed miss. No time shifts or fitted counterfactuals."""
from collections import Counter, namedtuple
from math import inf, isfinite, nextafter

from bounded import require

Frame = namedtuple("Frame", "seq due finish missed stage detail last phase prep lag queue service track")
CLOCK_EPS = 1e-8  # Only reconstruction checks. Deadlines are unmodified.


def classify(deadline, arrived, taken, decision, post, track, previous=None, wire=None):
    """First overdue prerequisite, then the two parallel completion branches."""
    if arrived > deadline:
        if previous and previous[0] > deadline:
            return "arrival", "previous_take"
        if wire is None:
            return "arrival", "no_start_stamp"
        start, prepared = wire
        if start > deadline:
            return "arrival", "read_not_started"
        return "arrival", "read_decode" if prepared > deadline else "wake"
    if taken > deadline:
        return "queue", "previous_post" if previous and previous[1] > deadline else "await_take"
    if post > deadline:
        return ("both" if track > deadline else "post_only",
                "decision" if decision > deadline else "after_decision")
    if track > deadline:
        return "track_only", "after_take"
    return "timely", "ok"


def spans(book):
    result = []
    for row in book["visits"]:
        start = row["start_s"]
        for name, key in (("admit", "admitted_s"), ("prepare", "prepared_s"),
                          ("independent", "reviewed_s"), ("final", "end_s")):
            result.append((start, row[key], str(row["generation"])+"."+name))
            start = row[key]
    joint = book["joint"]
    start = joint["start_s"]
    for name, key in (("freeze", "frozen_s"), ("retire", "retired_s"),
                      ("review", "reviewed_s"), ("final", "end_s")):
        result.append((start, joint[key], "joint."+name))
        start = joint[key]
    end = -inf
    for a, b, _ in result:
        require(end <= a <= b and isfinite(b), "bad_geometry_span")
        end = b
    return result


def rows(data, audit):
    j, p = data["journal"], data["playback"]["pipeline"]
    n = audit["complete"]["total"]
    first, dt = j["entered_s"], p["period_s"]
    origin = first - dt
    late = set(audit["complete"]["late"])
    require(p["max_ahead"] == 1 and all(len(p[k]) == n for k in
            ("preparation_ms", "arrival_lag_ms", "queue_ms")), "pipeline_length")
    wire = j.get("wire_s")
    require(wire is None or len(wire) == n, "wire_length")
    segments = spans(j["book"])
    previous = None
    arrivals, preparations, queued = [], [], []
    result = []
    for i in range(n):
        seq, due = i+1, first + i*dt
        cutoff = due + dt
        lag, wait, prep = (p[k][i] for k in ("arrival_lag_ms", "queue_ms", "preparation_ms"))
        require(all(isfinite(x) and x >= 0 for x in (lag, wait, prep)), "bad_pipeline_ms")
        arrived = due + lag/1000
        taken = arrived + wait/1000
        decision, post, track = j["decisions_s"][i], j["posted_s"][i], j["track_done"][i][1]
        require(taken <= min(decision, track)+CLOCK_EPS and decision <= post and
                (not previous or previous[1] <= taken+CLOCK_EPS), "pickup_order")
        if arrived >= cutoff:  # Existing missed_arrivals uses >=, delivery uses >.
            arrivals.append(seq)
        if previous and arrived < previous[1]:
            queued.append(seq)
        read = None
        if wire is not None:
            start, stop = wire[i]
            prepared = start + prep/1000
            require(isfinite(start) and abs(stop-arrived) <= CLOCK_EPS
                    and prepared <= arrived+CLOCK_EPS
                    and (not previous or previous[0] <= start+CLOCK_EPS), "wire_order")
            read = start, prepared
            if prepared > due:
                preparations.append(seq)
        stage, detail = classify(cutoff, arrived, taken, decision, post, track, previous, read)
        missed = seq in late
        require((stage != "timely") == missed, "miss_mismatch")
        last = "post" if post > track else "track" if track > post else "tie"
        phase = next((name for start, end, name in segments if start <= cutoff < end), "outside")
        result.append(Frame(seq, due-origin, max(post, track)-origin, missed, stage, detail,
                            last, phase, prep, lag, wait, (post-taken)*1000, (track-taken)*1000))
        previous = taken, post
    require(arrivals == p["missed_arrivals"] and queued == p["queued_behind_previous"]
            and (wire is None or preparations == p["late_preparations"]), "pipeline_ledger")
    return result


def window(frames, full):
    # Match completions.minimum exactly. An interior minimum is stored as
    # nextafter(t,+inf) but counted using bisect_right(t) and bisect_right(t+10).
    worst = full["worst_10s"]
    lo, span = worst["start_s"], worst["seconds"]
    latest = full["elapsed_s"] - span
    require(span == 10. and 0. <= lo <= latest, "invalid_window")
    if lo == 0. or lo == latest:
        chosen = [f for f in frames if lo <= f.finish < lo+span]
        if sum(not f.missed for f in chosen) == worst["count"]:
            return chosen
    t = nextafter(lo, -inf)
    require(0. <= t < latest and any(f.finish == t and not f.missed for f in frames),
            "missing_window_pivot")
    chosen = [f for f in frames if t < f.finish <= t+span]
    require(sum(not f.missed for f in chosen) == worst["count"], "window_count")
    return chosen


def summary(frames):
    missed = [f for f in frames if f.missed]
    def counts(key):
        return dict(sorted(Counter(getattr(f, key) for f in missed).items()))
    runs = []
    for f in missed:
        if not runs or runs[-1][1]+1 != f.seq:
            runs.append([f.seq, f.seq])
        else:
            runs[-1][1] = f.seq
    return dict(completed=len(frames), timely=len(frames)-len(missed), late=len(missed),
                first=counts("stage"), detail=counts("detail"), last=counts("last"),
                at_deadline=counts("phase"), run_starts=summary_starts(frames, runs),
                longest=max(runs, key=lambda a: a[1]-a[0], default=None))


def summary_starts(frames, runs):
    starts = {a for a, _ in runs}
    return dict(sorted(Counter(f.stage for f in frames if f.seq in starts).items()))
