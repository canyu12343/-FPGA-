"""Shared arm bookkeeping. No image or scoring reader imports."""
from collections import Counter
import math
from statistics import median

ARMS = ("refine", "plane", "flex", "flat_policy", "flex_policy")
KIND = "e97_single_view_flex_face_v1"
FIRST = "32edc8ec8cd0386f795af6096f7471ecf3adb0039b61836c448b430a5dae808f"


def need(ok, why):
    if not ok:
        raise ValueError(why)


def row(base, proposals, info):
    need(set(proposals) <= {"plane", "flex"}, "unknown_arm")
    record = dict(refine=base, info=info)
    for key in ("plane", "flex"):
        used = info[key] == "used"
        need(used == (key in proposals), "approval_mismatch")
        if used:
            need("dims" in base and "dims" in proposals[key], "missing_hull")
        record[key] = proposals[key] if used else dict(reason=info[key])
    if "flex" in proposals:
        evidence = {str(k): v for k, v in info["faces"].items() if v["reason"] == "selected"}
        amps = {str(k): v for k, v in info["amplitudes_mm"].items()}
        need(evidence and set(evidence) == set(amps) <= {"0", "1", "2"}, "missing_witness")
        for k, vote in evidence.items():
            need(math.isfinite(amps[k]) and vote["sign"]*amps[k] > 0.
                 and min(vote["gain_px"]) > 0. and vote["folds"] >= 4, "no_evidence")
    record["flat_policy"] = proposals.get("plane", base)
    record["flex_policy"] = proposals.get("flex", record["flat_policy"])
    return record


def verify_row(record):
    candidates = {k: record[k] for k in ("plane", "flex") if "dims" in record[k]}
    need(row(record["refine"], candidates, record["info"]) == record, "changed_fallback")


def decisions(records):
    info = [r["info"] for r in records.values()]
    return dict(plane=dict(Counter(r["plane"] for r in info)),
                flex=dict(Counter(r["flex"] for r in info)),
                faces=dict(Counter(d["reason"] for r in info for d in r.get("faces", {}).values())),
                proposed_groups=sum(any(d["reason"] == "selected" for d in r.get("faces", {}).values())
                                    for r in info),
                accepted_groups=sum(r["flex"] == "used" for r in info),
                changed_vs_flat=sum(r["flat_policy"] != r["flex_policy"] for r in records.values()))


def compare(scored, first, last, limits):
    """Use the official absolute relative errors. A refusal always fails."""
    boxes = [r for r in scored if r["role"] != "empty"]
    measured = [r for r in boxes if r["role"] == "measured"]
    result = dict(models=sum("rel_pct" in r[last] for r in boxes),
                  false=sum(bool(r[last]["false"]) for r in scored if r["role"] == "empty"),
                  tight=sum(bool(r[last]["tight"]) for r in boxes))
    for key, group, subset in (("sides", boxes, slice(0, 3)), ("four", boxes, slice(0, 4)),
                               ("range", measured, slice(4, 5)), ("five", measured, slice(0, 5))):
        passed = gain = loss = 0
        common = []
        for record in group:
            a, b = (max(record[k]["rel_pct"][subset]) if "rel_pct" in record[k] else math.inf
                    for k in (first, last))
            limit = limits[record["tier"]]
            passed += int(b < limit)
            gain += int(b < limit <= a)
            loss += int(a < limit <= b)
            if math.isfinite(a) and math.isfinite(b):
                common.append((a, b))
        result[key] = dict(n=len(group), passes=passed, gain=gain, loss=loss, common=len(common),
                           better=sum(int(y < x) for x, y in common),
                           worse=sum(int(x < y) for x, y in common),
                           med_pct=[round(float(median(v)), 5) for v in zip(*common)])
    need(result["sides"]["passes"] == sum(r[last]["pass_sides"] for r in boxes)
         and result["five"]["passes"] == sum(r[last]["pass_all"] for r in measured),
         "official_gate_mismatch")
    return result
