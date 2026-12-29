"""Compare original versus all eligible addresses on already frozen HD-A solids.

Only aggregate the old, published development split after per-frame inspection.
No threshold tuning, fitting, label loading, geometry replacement or export.
"""
from collections import Counter
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from paired_votes import audit_votes as records
from hd_witness_check import sampling

a, source, require = records.a, records.p.source, records.require


def trace(group, cam, frames, model, expected, tallies):
    held = [dict(disp_q=f["disp_q"].copy(), conf=f["conf"] & a.wire.CONF_LIVE)
            for f in frames[8:]]
    native = a.work._fields([(k["disp_q"], k["conf"]) for k in held], 3)
    check = a.hd._plain(a.work._one(model, cam, native))
    require(check == expected, "changed_native_decision")
    for axis in range(3):
        sample = sampling.audit(model, cam, held, axis=axis)
        for name in ("old", "full"):
            row = sample[name]
            scope = "swap" if group in records.SWAPS else "same"
            t = tallies.setdefault(f"{scope}_{name}_{axis}", Counter())
            t["frames"] += 3
            if not row["frames"]:
                t["unavailable"] += 3
                continue
            require(len(row["frames"]) == 3, "incomplete_comparison")
            t["capped"] += 3*int(row["eligible"] > 768)
            t["max_imbalance"] = max(t["max_imbalance"], row["max_phase_gap"]["gap"])
            for item in row["frames"]:
                for metric in ("conflict", "ok"):
                    x, y = (int(item[k][metric]) for k in ("sampled", "population"))
                    t[f"{metric}_{x}_{y}"] += 1
                t["flips"] += int(item["conflict_changed"] or item["support_changed"])


def run():
    a.isolated()
    pins = records.controls(source.OLD)
    ledger = {}
    for group, pin in pins.items():
        row, _, models = records.frozen(group, pin)
        ledger[group.replace("/", "_")] = (row, models, pin[1])
    visits = 0
    output = {}
    for key, stop, frames, cam in source.streams(ledger):
        if stop < 3:
            row, models, _ = ledger[key]
            suite, k = key.rsplit("_", 1)
            trace(suite+"/"+k, cam, frames, models[stop],
                  row["decision"]["detail"]["checks"]["linked"][stop], output)
            visits += 1
        del frames
    a.isolated()
    require(visits == 21 and len(output) == 12, "incomplete_development_audit")
    return dict(synthetic=True, diagnostic_only=True, publish=False, visits=visits,
                peak_mib=a.peak(), tally=output)


if __name__ == "__main__":
    print(json.dumps(run(), sort_keys=True, allow_nan=False))
