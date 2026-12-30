"""Wall-clock budgets from the eight anonymous OSR3 timelines, stdlib only."""
from hashlib import sha256
import csv
import io
import json
import math
from pathlib import Path
from statistics import median

SOURCE = "impaired_wire_20261230_050223_470644"
DIGEST = "5f0a4dc33eb7e1972a0b970880d4ec64543307092400588bd24aa7982d0b4931"
HERE = Path(__file__).resolve().parent
FIELDS = ("case", "lost", "prior_failure", "prior_done", "before", "eight", "to_vote",
          "confirm_gap", "total", "callback_gap", "init", "decode", "slot_copy",
          "process_fit", "parallel_elapsed", "parallel_rim", "parallel_lid")
PLAN = (1, 2, 3, 5)*2


def require(value, reason):
    if not value:
        raise ValueError(reason)


def project():
    """Re-extract timings only from the single pinned local numeric receipt."""
    folder = HERE.parents[2]/".sim_out"/"v19"
    source = folder/(SOURCE+".json")
    seal = source.with_suffix(".sha256")
    for f in (source, seal):
        require(f.resolve() == f and f.stat().st_size < 128*1024, "source path")
    raw = source.read_bytes()
    require(sha256(raw).hexdigest() == DIGEST == seal.read_text("ascii").strip(), "source seal")
    doc = json.loads(raw)
    require(doc["numeric_only"] and doc["real_camera"] and doc["enhanced"] and doc["parallel_cold"]
            and doc["release_check"] == "8+2/v1" and doc["transport"] == "OSR3"
            and not doc["browser"] and not doc["natural"] and not doc["metric_accuracy"]
            and doc["initialization_timeline"]["coverage"] == {"observed": 8}
            and len(doc["trials"]) == 8, "not the recorded cohort")
    output = io.StringIO()
    writer = csv.writer(output, lineterminator="\n")
    writer.writerow(FIELDS)
    for row in doc["trials"]:
        t = row["initialization"]
        attempts, proof = t["attempts"], row["origin"]
        require(row["isolated"] and row["precondition"] == "model_intact"
                and row["status"] == "confirmed" and row["result"] == "live"
                and proof["same_origin"] and proof["both_eyes_distinct"] and proof["count"] == 10
                and proof["generation"] == row["new_gen"] and row["new_gen"] != row["generation"]
                and (proof["seed_end"]-proof["first"]) % (1 << 32) == 7
                and (proof["challenges"][1]-proof["challenges"][0]) % (1 << 32) == 1
                and proof["challenges"][-1] == row["stop"] and 1 <= len(attempts) <= 2,
                "incomplete confirmation")
        a = attempts[-1]
        require(a["successful_seed"] and a["scope"] == "current" and a["decision"] == "installed"
                and a["policy"] == "two_walls" and a["worker"] == "proposal", "seed")
        prior, done = "none", 0.
        if len(attempts) == 2:
            b = attempts[0]
            require(b["scope"] == "current" and b["decision"] == "rejected"
                    and b["worker"] == "refused" and b["window_first_rx_ms"] == 0., "retry")
            prior, done = b["failure"], b["completion_seen_ms"]
        r = row["recovery_ms"]
        require(abs(a["window_first_rx_ms"]-r["before_seed"]) <= .002 and
                abs(a["window_rx_span_ms"]-r["eight_receipts"]) <= .002, "seed origin")
        values = [row["order"], row["size"], prior, done, r["before_seed"], r["eight_receipts"],
                  r["seed_to_first_vote"], r["confirmation"], row["first_rx_to_decision_ms"],
                  a["ready_to_collection_min_ms"], a["initialize_elapsed_ms"]]
        writer.writerow(values+[a["stages_ms"][k] for k in FIELDS[len(values):]])
    return output.getvalue()


def read(text):
    table = csv.DictReader(io.StringIO(text))
    require(tuple(table.fieldnames) == FIELDS, "schema")
    rows = []
    for line in table:
        require(set(line) == set(FIELDS), "columns")
        row = {k: (v if k == "prior_failure" else float(v)) for k, v in line.items()}
        require(all(math.isfinite(row[k]) and row[k] >= 0 for k in FIELDS if k != "prior_failure"),
                "duration")
        i = len(rows)
        require(i < 8 and row["case"] == i+1 and row["lost"] == PLAN[i], "trial order")
        require(row["prior_failure"] == {3:"motion_at_object", 4:"inconsistent_floor"}.get(i, "none")
                and (row["before"] > 0) == (row["prior_done"] > 0) == (i in (3, 4)), "retry")
        require(abs(row["total"]-sum(row[k] for k in ("before", "eight", "to_vote", "confirm_gap"))) <= .003,
                "wall accounting")
        require(row["to_vote"]+.003 >= row["callback_gap"]+row["init"] and
                row["init"]+.003 >= row["decode"]+row["slot_copy"]+row["process_fit"] and
                row["process_fit"] >= row["parallel_elapsed"] >= max(row["parallel_rim"], row["parallel_lid"]),
                "nested durations")
        rows.append(row)
    require(len(rows) == 8, "missing trial")
    return rows


def budget(r):
    t, fit = r["total"], r["process_fit"]
    lid, rim = r["parallel_lid"], r["parallel_rim"]
    # Sensitivities, not measured runs. No duration is subtracted twice.
    return dict(
        observed=t, after_eight=r["to_vote"], process_fit=fit, parallel=r["parallel_elapsed"],
        ready_marker=r["callback_gap"], decode_copy=r["decode"]+r["slot_copy"],
        no_decode_copy=t-r["decode"]-r["slot_copy"],
        same_fit_no_retries=r["eight"]+fit+r["confirm_gap"],
        lid_only=t-r["parallel_elapsed"]+lid,
        balanced=t-max(0., rim-lid)/2.,
        fit_budget=500.-(t-fit), vote_budget=500.-r["before"]-r["eight"]-r["confirm_gap"],
        overlap=max(0., min(r["before"]+r["eight"], r["prior_done"])-r["before"]))


def summary(rows):
    cases = list(map(budget, rows))
    print("ms                     min       p50       p95       max")
    for k in cases[0]:
        ordered = sorted(r[k] for r in cases)
        p95 = ordered[-2]*.35+ordered[-1]*.65  # linear interpolation over eight trials
        print(f"{k:20s} {ordered[0]:8.3f} {median(ordered):9.3f} {p95:9.3f} {ordered[-1]:9.3f}")
    print("case    total   noDecode   fitOnly   lidOnly   balance   fitCap  voteCap  overlap")
    for i, r in enumerate(cases):
        print(i+1, " ".join(f"{r[k]:9.3f}" for k in ("observed", "no_decode_copy", "same_fit_no_retries",
              "lid_only", "balanced", "fit_budget", "vote_budget", "overlap")))
