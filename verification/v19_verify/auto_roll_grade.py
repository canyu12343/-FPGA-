"""Second process, only after auto_roll.py has closed the development seal.

This program never submits a frame to a fitter. An eight-picture replay
after discovery is sensitivity on the same samples, never eight new frames.
"""
import argparse
from hashlib import sha256
from pathlib import Path
import re

from dev_roll import ROOT, path, read, require, save


def load(name):
    require(re.fullmatch(r"auto_roll_[0-9]{8}_[0-9]{6}_[0-9]{6}\.json", name),
            "need a development receipt filename")
    sealed = read(name)
    require(sealed["type"] == "v19_auto_development" and sealed["development_only"]
            and not sealed["board"] and not sealed["blind"]
            and sealed["independent_exposures_after_anchor"] is False
            and sealed["methods"] == ["auto", "last_reused"], "wrong development run")
    rows = sealed["rows"]
    require(len(rows) == 27 and all(len(r["checks"]) == (8 if "dims" in r["auto"] else 0)
                                    for r in rows.values()), "incomplete decision archive")
    return sealed


def decision(row):
    """Compare all geometry, ignoring diagnostics newly introduced by safety."""
    if "dims" not in row:
        return row["reason"]
    return tuple(row[key] for key in ("dims", "corners", "xyz", "rig_range_mm", "volume_cm3"))


def paired(original, trial):
    """Compare the two decisions for every identical input, including misses."""
    require(original["source"] == trial["source"] and original["mode"] == trial["mode"] and
            set(original["rows"]) == set(trial["rows"]), "mismatched fitters or sensors")
    require(not original.get("temporal_guard") and not original.get("compact"),
            "expected original unmodified protocol")
    summary = dict(same_initial=0, same_last=0, checks_before=0, checks_identical=0,
                   guarded=0, added=0, lost=0)
    for digest, first in original["rows"].items():
        second = trial["rows"][digest]
        summary["same_initial"] += int(decision(first["auto"]) == decision(second["auto"]))
        summary["same_last"] += int(decision(first["last_reused"]) == decision(second["last_reused"]))
        summary["checks_before"] += len(first["checks"])
        summary["checks_identical"] += sum(decision(a["result"]) == decision(b["result"])
                                          for a, b in zip(first["checks"], second["checks"]))
        before, after = "dims" in first["auto"], "dims" in second["auto"]
        if not before and after:
            require(trial.get("compact") and second["trace"].get("source") == "measured_compact",
                    "unexplained coverage change")
            proof = second["trace"]["held"]
            require(len(proof["gains_px"]) == 4 and min(proof["gains_px"]) > 2./64.,
                    "unsupported new fold")
            summary["added"] += 1
        elif before and not after:
            summary["lost"] += 1
        elif before and after:
            require(decision(first["auto"]) == decision(second["auto"]),
                    "guard changed an existing estimate")
        if second["trace"].get("half_check"):
            summary["guarded"] += 1
    print("paired original to trial", summary)
    return summary


def score(name, reference=None):
    sealed = load(name)
    rows = sealed["rows"]
    delta = paired(load(reference), sealed) if reference is not None else None
    # Keep the fitter and its provenance function out of the scoring process.
    # The original files may since have advanced. Score the sealed rows only.
    from grade import evaluate, report
    methods = sealed["methods"]
    first = report(evaluate(rows, methods), methods)
    repeated = []
    for k in range(8):
        check = {key: {"reused": r["checks"][k]["result"] if r["checks"] else r["auto"]}
                 for key, r in rows.items()}
        repeated.extend(evaluate(check, ["reused"]))
    sensitivity = report(repeated, ["reused"])
    files = (Path(__file__), Path(__file__).with_name("grade.py"))
    stamps = {f.relative_to(ROOT).as_posix(): sha256(f.read_bytes()).hexdigest() for f in files}
    require(sealed == read(name), "receipt advanced while scoring")
    save("auto_grade", dict(type="sealed_auto_development_scores", receipt=name,
         receipt_sha256=sha256(path(name).read_bytes()).hexdigest(), source=stamps,
         paired=delta, reference=reference,
         reference_sha256=sha256(path(reference).read_bytes()).hexdigest() if reference else None,
         first_and_last=first, dependent_rechecks=sensitivity, development_only=True,
         independent_exposures_after_anchor=False, board=False, blind=False, hardware_fps=None))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("receipt", help="auto_roll_YYYYMMDD_HHMMSS_ffffff.json")
    parser.add_argument("--against", help="same-source baseline receipt")
    args = parser.parse_args()
    score(args.receipt, args.against)
