"""Aggregate geometry and approval evidence. Never loads the private scorer."""
from collections import Counter

import numpy as np

from contract import FIRST, need
from floor_record import outcomes
from geometry_v11.v20.surface_scale import Contact, corners, criterion


KIND = "v20_e97_single_surface_scale_v1"
ARMS = ("refine", "points", "policy")


def row(base, proposals, info):
    used = info["reason"] == "used"
    need(set(proposals) == ({"points"} if used else set()), "approval_mismatch")
    need(info["rechecked"] is ("factor" in info), "missing_rechecks")
    if used:
        need("dims" in base and info["rechecked"] and "dims" in proposals["points"],
             "unsupported_adjustment")
    return dict(refine=base, info=info,
                points=proposals.get("points", dict(reason=info["reason"])),
                policy=proposals.get("points", base))


def proof(info, surface):
    blocks = info["blocks"]
    need([b["exposures"] for b in blocks] == [4, 2, 2] and info["axes"] == sorted(surface.views)
         and abs(surface.dc-info["dc"]) < 1.e-8, "invalid_split")
    train = blocks[0]["check"]
    shift = train["shift_px"]
    scale = criterion.factor(info["dc"], shift)
    need(abs(scale-info["factor"]) < 1.e-10 and train["faces"] == blocks[0]["by_face"]
         and train["n"] == blocks[0]["distinct"], "different_scale")
    for i, block in enumerate(blocks):
        need(block["stereo"] >= block["interior"] >= block["check"]["n"], "wrong_count")
        for key in (("check", "cycles", "common") if i else ("check",)):
            test = block[key]
            criterion.supported(test, shift, train["faces"], train=i == 0)
            need(all(a in surface.views or n == 0 for a, n in enumerate(test["faces"]))
                 and 0 <= test["deletion_px"] and test["improved"] <= test["n"]
                 and 0. <= test["vertical_px"] and 0. <= test["residual_px"]
                 and test["min_gain_px"] <= abs(shift)+1.e-8, "unsupported_improvement")
            if key == "cycles":
                need(test["n"] <= min(train["n"], block["interior"])
                     and all(a <= b for a, b in zip(test["faces"], train["faces"], strict=True)),
                     "impossible_cycle")
            if key == "common":
                need(test["n"] == info["repeated"]
                     and test["faces"] == blocks[1]["common"]["faces"]
                     and all(a <= b for a, b in zip(test["faces"], block["cycles"]["faces"],
                                                     strict=True)), "different_landmarks")
    return scale


def verify(record, cam):
    base, info, model = record["refine"], record["info"], record["points"]
    proposals = {"points": model} if "dims" in model else {}
    need(record == row(base, proposals, info), "wrong_fallback")
    if info["rechecked"]:
        need("dims" in base, "missing_anchor")
        geom = Contact.build(cam, info["normal"], info["height_mm"], base)
        scale = proof(info, corners.Surface(geom))
        if proposals:
            expected = criterion.proposal(geom, scale)
            need(set(expected) == set(model) and model.get("accuracy_verified") is False
                 and all(np.allclose(model[k], v, atol=1.e-7, rtol=1.e-10)
                         for k, v in expected.items()), "different_proposal")


def decisions(records):
    info = [r["info"] for r in records.values()]
    blocks = [x["blocks"] for x in info if x.get("blocks")]
    return dict(anchors=sum("dims" in r["refine"] for r in records.values()),
                detected=len(blocks), stereo=sum(b[0].get("stereo", 0) for b in blocks),
                interior=sum(b[0].get("interior", 0) for b in blocks),
                distinct=sum(b[0].get("distinct", 0) for b in blocks),
                four_sites=sum(b[0].get("distinct", 0) >= 4 for b in blocks),
                roof=sum(b[0].get("by_face", [0])[0] > 0 for b in blocks),
                first_recheck=sum(len(b) >= 2 for b in blocks),
                second_recheck=sum(len(b) == 3 for b in blocks),
                rechecked=sum(x["rechecked"] for x in info),
                accepted=sum(x["reason"] == "used" for x in info),
                changed=sum(r["policy"] != r["refine"] for r in records.values()),
                reasons=dict(Counter(x["reason"] for x in info)))
