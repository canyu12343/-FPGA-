"""Reconcile only two named 605-frame development receipts. No replay."""
from bounded import peak, require, restrict

if __name__ == "__main__":
    restrict()

import json
import sys
from receipts import SEALS, read, verify
from windows import rows, summary, window


def stats(frames):
    info = summary(frames)
    info["range"] = [frames[0].seq, frames[-1].seq]
    if info["longest"] is not None:
        first = next(f for f in frames if f.seq == info["longest"][0])
        info["run_opening"] = dict(stage=first.stage, phase=first.phase,
                                  **{k+"_ms": round(getattr(first, k), 3)
                                     for k in ("prep", "lag", "queue", "service", "track")})
    return info


def diagnose(data, label):
    clock = verify(data, label)
    whole = clock["complete"]
    frames = rows(data, clock)
    worst = window(frames, whole)
    binding = data["binding"]
    require(binding["full_movie"] is True and binding["frame_count"] == 605
            and len(binding["shards"]) == 28, "partial_movie")
    events = data["hands_free"]["session"]["events"]
    key = (binding, data["frozen"], tuple((e["first"], e["seal"], e["retired"]) for e in events))
    book = data["journal"]["book"]
    third, joint = book["visits"][2], book["joint"]
    enter, retire = events[2]["seal"], events[2]["retired"]
    dt = data["playback"]["pipeline"]["period_s"]
    # Last eligible sequence is retire-1. Reuse the original arithmetic order.
    deadline = data["journal"]["entered_s"]+(retire-2)*dt+dt
    margins = {k: round((deadline-value)*1000, 3) for k, value in (
        ("release", third["released_s"]), ("admitted", third["admitted_s"]),
        ("prepared", third["prepared_s"]), ("independent", third["reviewed_s"]),
        ("frozen", joint["frozen_s"]), ("ready", data["audit"][2]["ready"]))}
    report = dict(
        sha256=SEALS[label], peak_replay_mib=data["peak_mib"],
        acceptance=dict(complete_hz=round(whole["on_time_hz"], 4),
                        elapsed_s=whole["elapsed_s"],
                        worst_start_s=whole["worst_10s"]["start_s"],
                        linked=clock["linked"]["count"], passed=clock["target_reached"]),
        whole=stats(frames), worst=stats(worst), after_third=stats(frames[enter:]),
        third_before_withdrawal=stats(frames[enter:retire-1]),
        third=dict(seal=enter, retired=retire, ms_to_last_deadline=margins,
                   admission_ms=round(third["admission_ms"], 3),
                   prepare_ms=round(third["prepare_ms"], 3),
                   independent_ms=round(third["independent_ms"], 3),
                   freeze_ms=round(joint["freeze_ms"], 3),
                   review_ms=round(joint["review_ms"], 3),
                   release_to_ready_ms=round((data["audit"][2]["ready"]-
                                              third["released_s"])*1000, 3)))
    return key, report


def compare():
    key = None
    result = {}
    for label in SEALS:
        current, info = diagnose(read(label), label)
        require(key is None or current == key, "different_movie_plan_or_windows")
        key = current
        result[label] = info
    return result


def main():
    require(sys.argv[1:] in ([], ["--json"]), "usage: diagnose.py [--json]")
    result = compare()
    if sys.argv[1:]:
        print(json.dumps(result, sort_keys=True, ensure_ascii=True, allow_nan=False))
    else:
        for label, info in result.items():
            print(label, info["acceptance"])
            for group in ("whole", "worst", "after_third"):
                f = info[group]
                print(group, f["range"], f["timely"], "/", f["completed"], f["first"],
                      "previous_take", f["detail"].get("previous_take", 0),
                      "starts", f["run_starts"], "longest", f["longest"])
            print("third", info["third"])
    print("diagnostic_peak_MiB", peak(), file=sys.stderr)


if __name__ == "__main__":
    main()
