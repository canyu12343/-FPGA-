"""Model and evidence replay before the private evaluator is allowed to load."""
from collections import Counter
import math
from statistics import median

import numpy as np

from contract import FIRST, need, compare
from geometry_v11.v20.floor_single import Contact, RAW
from geometry_v11.v20.floor_anchor import optic as op

KIND = "v20_e97_single_floor_optical_v1"
ARMS = ("refine", "contact", "photo", "contact_policy", "photo_policy")


def row(base, candidates, info):
    need(set(info["methods"]) == set(RAW) and set(candidates) <= set(RAW), "wrong_arms")
    need(info["supported"] == ("photo" in info["factors"]), "missing_optical_evidence")
    out = dict(refine=base, info=info)
    for key in RAW:
        why = info["methods"][key]
        need((why == "used") == (key in candidates), "approval_mismatch")
        if key in candidates:
            need(key in info["factors"] and "dims" in base and "dims" in candidates[key],
                 "unwitnessed_model")
        out[key] = candidates.get(key, dict(reason=why))
        # The two policies have the same original fallback. Never fall back
        # from the optical treatment to an unrequested contact adjustment.
        out[key+"_policy"] = candidates.get(key, base)
    return out


def proof(data):
    basis, held = data["training"], data["validation"]
    shift = basis["shift_px"]
    need(data["peak_px"] > 2. and max(op.CODE, 3.*basis["sensitivity_px"]) <= abs(shift) <= .75
         and abs(1./(1.+shift/data["peak_px"])-data["floor_scale"]) < 1.e-10,
         "wrong_optical_scale")
    need(data["regions"] >= 6 and 48 <= data["sites"] <= 192
         and len(data["site_sha256"]) == 64 and len(data["folds"]) == 2
         and {f["held"] for f in data["folds"]} == {0, 1}
         and sum(f["n"] for f in data["folds"]) == data["sites"], "wrong_fold")
    op.agree(basis, held, "half_mismatch")
    need(held["shift_px"]*shift > 0., "opposite_half")
    all_estimates = [basis, held]
    for fold in data["folds"]:
        test = fold["n"]
        train = data["sites"]-test
        fit = fold["estimate"]
        all_estimates.append(fit)
        op.agree(basis, fit, "fold_mismatch")
        need(24 <= test <= 96 and shift*fit["shift_px"] > 0.
             and train*.5 <= fold["train_texture"] <= train and test*.5 <= fold["texture"] <= test
             and test*.75 <= fold["native"] <= test and min(fold["gain"], fold["whole_gain"]) > 0.
             and fold["control"]-fold["whole_gain"] < .25, "insufficient_support")
    for key in ("horizontal", "range"):
        a, b = data["directions"][key]
        op.agree(a, b, "angle_conflict")
        need(min(a["gain"], b["gain"]) > 0., "regional_regression")
        all_estimates.extend((a, b))
    need(all(0. <= entry["sensitivity_px"] <= .12 and entry["regions"] >= 6
             and abs(entry["shift_px"]) <= .75 for entry in all_estimates), "weak_geometry")


def verify(record, cam):
    base, info = record["refine"], record["info"]
    candidates = {k: record[k] for k in RAW if "dims" in record[k]}
    need(record == row(base, candidates, info), "wrong_fallback")
    if "plane" not in info:
        need(not candidates and not info["factors"] and not info["supported"], "missing_plane")
        return
    plane = info["plane"]
    contact = Contact.build(cam, plane["normal"], plane["height_mm"], base)
    need(all(np.allclose(plane[k], v, atol=1.e-7, rtol=0.)
             for k, v in contact.describe().items()), "inconsistent_contact")
    if info["supported"]:
        proof(info["optical"])
    need("contact" in info["factors"] and set(info["factors"]) <= set(RAW), "unknown_factor")
    for arm, factor in info["factors"].items():
        floor = 1. if arm == "contact" else info["optical"]["floor_scale"]
        need(abs(contact.factor(floor)-factor) < 1.e-9, "wrong_factor")
        if arm in candidates:
            match = contact.proposal(floor)
            need(all(np.allclose(match[k], candidates[arm][k], atol=1.e-7, rtol=1.e-10)
                     for k in ("dims", "corners", "xyz", "volume_cm3", "rig_range_mm")),
                 "different_proposal")


def decisions(records):
    rows = list(records.values())
    return dict(ground=sum("plane" in r["info"] for r in rows),
                optical_support=sum(r["info"]["supported"] for r in rows),
                both=sum(all("dims" in r[m] for m in RAW) for r in rows),
                changed={m: sum("dims" in r[m] and abs(r["info"]["factors"][m]-1.) > 1.e-10
                                for r in rows) for m in RAW},
                reasons={m: dict(Counter(r["info"]["methods"][m] for r in rows)) for m in RAW})


def outcomes(scored, before, after, limits):
    result = compare(scored, before, after, limits)
    boxes = [r for r in scored if r["role"] != "empty"]
    for j, key in enumerate(("length", "width", "height", "volume")):
        passed = gain = loss = 0
        paired = []
        for r in boxes:
            a, b = (float(r[m]["rel_pct"][j]) if "rel_pct" in r[m] else math.inf
                    for m in (before, after))
            limit = limits[r["tier"]]
            passed += int(b < limit)
            gain += int(b < limit <= a)
            loss += int(a < limit <= b)
            if math.isfinite(a) and math.isfinite(b):
                paired.append((a, b))
        result[key] = dict(n=len(boxes), passes=passed, gain=gain, loss=loss,
                           common=len(paired), better=sum(y < x for x, y in paired),
                           worse=sum(x < y for x, y in paired),
                           med_pct=[round(float(median(v)), 5) for v in zip(*paired)])
    return result
