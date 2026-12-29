"""Verify one synthetic live.json receipt and reconstruct its playback budgets.

Usage: python -B -X utf8 audit_playback.py NAME LIVE_SHA256 [--frames]
No movie reader, solver, image, packet, pose, score or source import.
Only a labelled in_motion receipt may be opened. Results go to stdout.
"""
from argparse import ArgumentParser
from collections import Counter
from hashlib import sha256
import json
from math import isclose, isfinite
from pathlib import Path
import re


ROOT = Path(__file__).resolve().parents[3]
FOLDER = ROOT/".sim_out"/"v20"/"in_motion"
PIPELINE = "one_ahead_native_projection_v1"
MODES = {PIPELINE, "audited_native_projection_v1", "reference_live_roundtrip_v1"}
LIMIT = 4*1024*1024


def need(condition, reason):
    if not condition:
        raise ValueError(reason)


def parse(data, seal):
    need(len(data) <= LIMIT and sha256(data).hexdigest() == seal, "receipt_sha256")
    def unique(entries):
        row = dict(entries)
        need(len(row) == len(entries), "duplicate_key")
        return row
    return json.loads(data, object_pairs_hook=unique)


def read(name, seal):
    need(re.fullmatch(r"[a-z][a-z0-9_]{1,30}", name) and
         re.fullmatch(r"[a-f0-9]{64}", seal), "label_and_live_sha256_required")
    path = FOLDER/name/"live.json"
    need(path.resolve() == path and path.is_file() and path.stat().st_size <= LIMIT,
         "missing_or_indirect_receipt")
    with path.open("rb") as source:
        return parse(source.read(LIMIT+1), seal)


def number(x):
    need(type(x) in (int, float) and isfinite(x) and x >= 0, "invalid_time")
    return x


def clock_vector(values, count):
    need(type(values) is list and len(values) == count, "wrong_clock_length")
    return [number(x) for x in values]


def agree(value, recorded):
    # Input clocks were subtracted at different absolute perf_counter epochs.
    # This tolerance is only for redundant field checks, never for a deadline.
    need(isclose(value, number(recorded), rel_tol=1.e-8, abs_tol=1.e-5), "clock_disagreement")


def percentiles(values):
    if not values:
        return None
    s = sorted(values)
    def q(fraction):
        z = (len(s)-1)*fraction
        i = int(z)
        return s[i]+(z-i)*(s[min(i+1,len(s)-1)]-s[i])
    return [q(.5), q(.95), s[-1]]


def tag(value):
    if not value:
        return "unspecified"
    return value if type(value) is str and re.fullmatch(r"[a-zA-Z0-9_]{1,80}", value) else "other"


def _windows(doc, n, period):
    """Independent of any inferred geometry. An open window is necessary only."""
    state = doc["hands_free"]["session"]
    events = state["events"]
    need(state["first"] == 1 and state["last"] == n and state["cut"] is None
         and type(events) is list and len(events) <= 3, "session_scope")
    active, available = [0]*n, [False]*n
    summary, delivered = [], []
    earliest = 1
    for generation, e in enumerate(events, 1):
        issued, retired = e["issued"], e["retired"]
        need(e["generation"] == generation and type(issued) is int and earliest <= issued <= n
             and (retired is None or type(retired) is int and issued < retired <= n),
             "request_order")
        first, last, seal = issued+4, issued+14, issued+94
        held_until = n+1 if retired is None else retired
        stable = n >= last and held_until > last
        need((e["first"], e["last"], e["seal"]) == (first, last, seal)
             and e["stationary"] is stable and e["incomplete"] is (seal > n)
             and doc["timeline"][issued-1][1] == "request", "history_order")
        if retired is not None:
            need(doc["timeline"][retired-1][1] == e["why"], "wrong_retirement")
        for seq in range(issued, held_until):
            need(not active[seq-1], "overlapping_requests")
            active[seq-1] = generation
            available[seq-1] = seq > seal
        if seal <= n:
            delivered.append(dict(generation=generation, issued=issued, first=first,
                                  last_live=last, released=seal))
        summary.append(dict(generation=generation, issued=issued, still=[first, first+7],
                            witnesses=[first+8, last], stationary=stable, seal_due=seal,
                            delivered=seal <= n, earliest_possible=seal+1,
                            nominal_delay_ms=95*period, retired=retired,
                            retired_reason=tag(e["why"]) if retired is not None else None,
                            held_after_seal_frames=max(0, held_until-seal-1)))
        earliest = seal+7
    need(doc["delivered"] == delivered, "history_deliveries")
    need([row[0] for row in doc["timeline"] if row[1] == "request"] ==
         [e["issued"] for e in events], "request_timeline")
    audits = doc["audit"]
    need(len(audits) == len(delivered), "missing_audit")
    for i, audit in enumerate(audits):
        need(audit["visit"] == i+1 and audit["first"] == events[i]["first"], "wrong_visit")
        summary[i].update(eligible=audit["eligible"], fit_reason=tag(audit["reason"]),
                          visit_work_ms=(number(audit["ready"])-number(audit["start"]))*1000.)
        for key in ("admission_ms", "support_ms", "solver_ms"):
            if audit.get(key) is not None:
                summary[i][key] = number(audit[key])
        need(summary[i]["visit_work_ms"] >= 0, "negative_visit_time")
    return active, available, summary


def _future_bounds(windows, n):
    """Schedule lower bounds only. Never emit a command or predict a pose."""
    first = max(n+1, windows[-1]["seal_due"]+7) if windows else n+1
    upcoming = []
    for generation in range(len(windows)+1, 4):
        possible = first+95
        upcoming.append(dict(generation=generation, earliest_request=first,
                             earliest_seal=first+94, earliest_possible=possible,
                             min_prefix_shards=(possible+21)//22 if possible <= 605 else None))
        first += 101
    return upcoming


def analyze(doc, *, frames=False):
    need(doc["synthetic"] is True and doc["diagnostic_only"] is True and
         all(doc[k] is False for k in ("physical", "blind", "metric_authorized", "rtl_continuous",
                                       "accuracy_verified", "identity_verified"))
         and doc["transport"] == "memory" and doc["hands_free"]["authorized"] is False,
         "synthetic_nonblind_diagnostic_only")
    mode, t = doc["decoder"], doc["playback"]
    n = doc["binding"]["frame_count"]
    need(mode in MODES and type(n) is int and 0 < n <= 605
         and len(doc["decisions"]) == len(doc["timeline"]) == n
         and t["scope"] == "one_process_memory_diagnostic" and t["physical"] is False,
         "unexpected_replay")
    agree(94_400_000/(3024*750), doc["nominal_hz"])
    period = 1000./doc["nominal_hz"]
    active, held, windows = _windows(doc, n, period)
    arrival = clock_vector(t["arrival_ms"], n)
    decision = clock_vector(t["decided_ms"], n)
    total = number(t["total_s"])
    need(arrival[0] == 0 and total > 0 and decision[-1] <= 1000*total+1.e-5
         and all(a < b for a,b in zip(arrival, arrival[1:]))
         and all(a <= b for a,b in zip(decision, decision[1:])), "clock_order")
    if n > 1:
        agree((n-1)*1000/arrival[-1], t["interarrival_hz"])
    p = t.get("pipeline")
    need((p is not None) == (mode == PIPELINE), "clock_mode")
    if p is not None:
        agree(period, 1000*number(p["period_s"]))
        lag = clock_vector(p["arrival_lag_ms"], n)
        queue = clock_vector(p["queue_ms"], n)
        prep = clock_vector(p["preparation_ms"], n)
        need(p["max_ahead"] == 1 and 0 <= p["max_pending_history"] <= 8,
             "unbounded_pipeline")
        for i in range(n):
            agree(arrival[i], i*period+lag[i]-lag[0])
            need(queue[i] < 120. and (i == 0 or arrival[i]+queue[i]+1.e-5 >= decision[i-1]),
                 "queue_order")
        source_s = (n*period+lag[-1])/1000.
        through_s = source_s+(decision[-1]-arrival[-1])/1000.
        agree(n/source_s, p["source_hz"])
        agree(n/through_s, p["through_decision_hz"])
    else:
        need(all(a <= b for a,b in zip(decision, arrival[1:])), "serial_overlap")
        lag = [a-i*period for i,a in enumerate(arrival)]
        queue, prep = [None]*n, [None]*n
        source_s = through_s = None

    rows, permitted, joint = [], [], []
    for i, (outcome, phase) in enumerate(zip(doc["decisions"], doc["timeline"], strict=True)):
        seq, ok, both, why = outcome
        need(type(seq) is int and seq == phase[0] == i+1 and phase[2] == active[i]
             and type(ok) is type(both) is bool and not (both and not ok), "decision_order")
        if ok:
            need(held[i] and windows[active[i]-1]["eligible"] is True, "premature_permit")
            permitted.append(seq)
        if both:
            need(active[i] == 3 and doc["joint_accepted"] is True, "invalid_joint")
            joint.append(seq)
        elapsed = decision[i]-arrival[i]
        service = elapsed-(queue[i] or 0.)
        need(elapsed >= 0. and service >= -1.e-5, "negative_service")
        excess = lag[i]+elapsed-period
        stage = None
        if excess > 0.:
            if lag[i] >= period:
                stage = "arrival"
            elif p is None:
                stage = "post_arrival"
            elif lag[i]+queue[i] > period:
                stage = "queue"
            else:
                stage = "consumer"
        rows.append(dict(seq=seq, phase=tag(phase[1]), visit=active[i], reason=tag(why),
                         permitted=ok, joint=both, held_after_seal=held[i],
                         preparation_ms=prep[i], arrival_lag_ms=lag[i], queue_ms=queue[i],
                         service_ms=max(0.,service) if p is not None else None,
                         decision_ms=elapsed, slack_ms=-excess, late_at=stage))

    missed = [r for r in rows if r["late_at"]]
    late = [r["seq"] for r in missed]
    missed_arrivals = [i+1 for i,x in enumerate(lag) if x >= period]
    timely = [r for r in rows if not r["late_at"]]
    good = [r["seq"] for r in timely if r["permitted"]]
    together = [r["seq"] for r in timely if r["joint"]]
    need(len(late) == t["missed_deadlines"] and permitted == doc["permitted"]
         and joint == doc["joint_permitted"] and good == t["permitted_by_deadline"]
         and together == t["joint_by_deadline"], "decision_ledger_disagreement")
    if p is not None:
        need(p["missed_decisions"] == late and p["missed_arrivals"] == missed_arrivals,
             "pipeline_deadline_disagreement")
    for e in windows:
        still = rows[e["still"][0]-1:e["still"][1]]
        offers = [r for r in rows if r["visit"] == e["generation"] and r["permitted"]]
        on_time = [r for r in offers if not r["late_at"]]
        e.update(still_received=len(still),
                 still_decision_ms_p50_p95_max=percentiles([r["decision_ms"] for r in still]),
                 still_missed=[r["seq"] for r in still if r["late_at"]],
                 first_permit=offers[0]["seq"] if offers else None, permits=len(offers),
                 first_timely_permit=on_time[0]["seq"] if on_time else None,
                 timely_permits=len(on_time))
        if on_time:
            e["request_to_timely_ms"] = decision[on_time[0]["seq"]-1]-decision[e["issued"]-1]
    totals = dict(arrivals=n, arrived_before_next_slot=n-len(missed_arrivals),
                  timely_decisions=len(timely), held_after_seal=sum(held),
                  permits=len(permitted), timely_permits=len(good),
                  joint_permits=len(joint), timely_joint_permits=len(together))
    def rates(seconds):
        return {k:v/seconds for k,v in totals.items()}
    summary = dict(mode=mode, period_ms=period, counts=totals, wall_s=total,
                   synthetic=True, physical=False, metric_authorized=False,
                   wall_hz=rates(total), interarrival_hz=t["interarrival_hz"],
                   decision_reasons=dict(Counter(r["reason"] for r in rows)),
                   timeline_states=dict(Counter(r["phase"] for r in rows)),
                   late_by_stage=dict(Counter(r["late_at"] for r in missed)),
                   late_by_reason=dict(Counter(r["reason"] for r in missed)),
                   missed_arrivals=missed_arrivals, missed_decisions=late,
                   timely_permits=good, timely_joint_permits=together, windows=windows,
                   unissued_lower_bounds=_future_bounds(windows, n),
                   joint_reason=tag(doc.get("joint_reason")),
                   solved_after_end=doc["hands_free"]["solved_after_end"],
                   ms_p50_p95_max={key:percentiles([r[key] for r in rows if r[key] is not None])
                                   for key in ("preparation_ms", "arrival_lag_ms", "queue_ms",
                                               "service_ms", "decision_ms")},
                   worst_late=sorted(missed, key=lambda r:r["slack_ms"])[:5])
    if p is not None:
        summary.update(source_hz=n/source_s, through_decision_s=through_s,
                       through_decision_hz=rates(through_s),
                       late_preparations=p["late_preparations"], peak_process=p["peak_process"])
    if frames:
        summary["frames"] = rows
    return summary


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("name")
    parser.add_argument("sha256")
    parser.add_argument("--frames", action="store_true", help="include all per-frame budgets")
    args = parser.parse_args()
    try:
        summary = analyze(read(args.name, args.sha256), frames=args.frames)
        summary.update(receipt=args.name, receipt_sha256=args.sha256)
        print(json.dumps(summary, ensure_ascii=False, allow_nan=False, indent=2))
    except (OSError, KeyError, ValueError, TypeError, IndexError, OverflowError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
