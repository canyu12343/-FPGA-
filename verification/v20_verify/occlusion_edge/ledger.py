"""Model-only record checks and aggregate paired statistics. No external data imports."""
from collections import Counter
import math
from statistics import median
import numpy as np

from contract import need, compare, FIRST   # frozen flex_face protocol, no grader imports
from geometry_v11.v20 import occlusion_edge as edge
from geometry_v11.v20.occlusion_edge.evidence import Plane

KIND = "v20_e97_short_occlusion_transfer_v1"
RAW = edge.METHODS
ARMS = ("refine", *RAW, *(m+"_policy" for m in RAW), "witness_policy")


def row(base, candidates, info):
    methods = info["methods"]
    need(set(methods) == set(RAW) and set(candidates) <= set(RAW), "unknown_method")
    need(info["complete"] or (not candidates and not info["discriminates"]), "missing_witness")
    out = dict(refine=base, info=info)
    for m in RAW:
        need((methods[m] == "used") == (m in candidates), "wrong_approval")
        if m in candidates:
            need("dims" in base and "dims" in candidates[m], "missing_model")
            edge.gate(info, m)
        out[m] = candidates.get(m, dict(reason=methods[m]))
        out[m+"_policy"] = candidates.get(m, base)
    out["witness_policy"] = edge.choose(base, candidates, info)
    return out


def verify(record, cam):
    info = record["info"]
    candidates = {k: record[k] for k in RAW if "dims" in record[k]}
    need(row(record["refine"], candidates, info) == record, "changed_fallback")
    if not info["complete"]:
        return
    region = edge.Region.build(cam, record["refine"])
    need(info["axis"] == region.wall.index and info["eye"] == region.target
         and info["rows"] == region.y[:, 1].tolist(), "different_edge")
    ids = info["eligible"]
    need(4 <= len(ids) <= len(region.y) and sorted(set(ids)) == ids
         and ids[0] >= 0 and ids[-1] < len(region.y)
         and ids[-1]-ids[0] >= len(region.y)//2, "wrong_bands")
    split = [(ids, ids), (ids[::2], ids[1::2]), (ids[1::2], ids[::2])]
    px = region.edges[region.target]
    px = region.sign*(px-px[..., edge.ZERO, None]).mean(axis=(0, 1))
    for fold, (train, held) in zip(info["folds"], split, strict=True):
        need(fold["train"] == train and fold["test"] == held and set(fold["fits"]) == set(RAW),
             "wrong_split")
        free = Plane(*fold["bg_abc"]).check_strip(region, ids)
        need(abs(free-fold["min_free_px"]) < 1.e-7
             and min(fold["train_corr"], fold["held_corr"]) >= .65
             and 0. <= max(fold["train_q_px"], fold["held_q_px"]) <= .50
             and .5 <= fold["gain"] <= 2., "missing_transfer_evidence")
        for fit in fold["fits"].values():
            k = fit["index"]
            need(type(k) is int and 0 <= k < len(px) and abs(px[k]-fit["shift_px"]) < 1.e-7
                 and 0 <= fit["wins"] <= len(held)
                 and all(math.isfinite(fit[v]) and fit[v] >= 0.
                         for v in ("control", "held", "fixed", "blur_span_px")), "bad_profile")
    need(info["discriminates"] == edge.discriminates(info), "different_negative_control")
    for m in RAW:
        index = info["folds"][0]["fits"][m]["index"]
        need(abs(region.changes[index]-info["width_changes_mm"][m]) < 1.e-7, "wrong_width")
        if m in candidates:
            rebuilt = region.model(index)
            need(all(np.allclose(rebuilt[k], record[m][k], atol=1.e-7, rtol=1.e-10)
                     for k in ("corners", "dims", "xyz", "volume_cm3", "rig_range_mm")),
                 "unrelated_endpoint")


def decisions(records):
    rows = list(records.values())
    return dict(complete=sum(r["info"]["complete"] for r in rows),
                discriminates=sum(r["info"]["discriminates"] for r in rows),
                accepted={m: sum("dims" in r[m] for r in rows) for m in RAW},
                changed=sum(r["witness_policy"] != r["refine"] for r in rows),
                methods={m: dict(Counter(r["info"]["methods"][m] for r in rows)) for m in RAW})


def outcomes(scored, before, after, limits):
    """Original denominators and strict gate. Include separate width and volume."""
    result = compare(scored, before, after, limits)
    boxes = [r for r in scored if r["role"] != "empty"]
    for key, component in (("width", 1), ("volume", 3)):
        passed = gain = loss = 0
        shared = []
        for r in boxes:
            x, y = (float(r[m]["rel_pct"][component]) if "rel_pct" in r[m] else math.inf
                    for m in (before, after))
            limit = limits[r["tier"]]
            passed += int(y < limit)
            gain += int(y < limit <= x)
            loss += int(x < limit <= y)
            if math.isfinite(x) and math.isfinite(y):
                shared.append((x, y))
        result[key] = dict(n=len(boxes), passes=passed, gain=gain, loss=loss,
                           common=len(shared), better=sum(y < x for x, y in shared),
                           worse=sum(y > x for x, y in shared),
                           med_pct=[round(float(median(values)), 5) for values in zip(*shared)])
    return result
