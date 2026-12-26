"""Attach a sealed V19 fit to the same 27 verified E97 development exposures.

No solver runs here. The viewer never imports the grading tool. Older, measured
and empty cases stay in their original order, including all rejection cases.
"""
import re
from hashlib import sha256
import traceback

from dev_roll import OUT, np, require, read, path
from dev_pixels import get
import guide_history
import ground_history
import studio_history as original

ACTIVE = OUT/"active_review.json"
FIT = "refine"


def linked(prediction, scores):
    require(re.fullmatch(r"precision_predictions_\d{8}_\d{6}_\d{6}\.json", prediction)
            and re.fullmatch(r"precision_scores_\d{8}_\d{6}_\d{6}\.json", scores),
            "development run names")
    p, s = read(prediction), read(scores)
    for pack in (p, s):
        require(pack["development_only"] is True and pack["blind"] is False and
                pack["board"] is False and pack["accuracy_verified"] is False and
                len(pack["rows"]) == 27, "not the complete development roll")
    require(p["type"] == "precision_predictions" and s["type"] == "precision_development_score"
            and s["source"] == sha256(path(prediction).read_bytes()).hexdigest()
            and FIT in p["methods"] and len(p["methods"]) == len(set(p["methods"]))
            and len(p["rows"]) == len(set(r["source"] for r in s["rows"]))
            and set(p["rows"]) == {r["source"] for r in s["rows"]}, "different roll or score")
    identity = dict(prediction=prediction, scores=scores, strategy=FIT, fit_sha=s["source"],
                    score_sha=sha256(path(scores).read_bytes()).hexdigest())
    return identity, p, s


def read_selected():
    require(ACTIVE.resolve(strict=True) == ACTIVE, "redirected review record")
    pinned = get(ACTIVE)
    identity, p, s = linked(pinned["prediction"], pinned["scores"])
    require(identity == pinned, "selection no longer matches the sealed review")
    return identity, p, s


def attach(index, packets, originals, identity, predictions, scores):
    require(index["origin"] == "development" and index["live"] is False and
            len(index["items"]) == len(packets) == len(originals) == 27, "review entries")
    by_prefix = {ref[:7]: row["sensor_sha256"] for ref, row in originals.items()}
    labels = {row["source"]: row for row in scores["rows"]}
    require(len(by_prefix) == 27 and set(by_prefix.values()) == set(predictions["rows"])
            == set(labels), "ambiguous or mismatched review")
    used = set()
    for i, (item, (m, _)) in enumerate(zip(index["items"], packets, strict=True)):
        token = by_prefix[item["ref"]]
        require(token not in used and m["sensor_digest"] == token[:12] and
                m["sample"] == item and item["index"] == i and not m["live"]
                and m["origin"] == "development" and m["frames"] == 8,
                "different exposure in the original viewer")
        used.add(token)
        row = labels[token]
        require(row["role"] == item["partition"] and (row["tier"] or 0) == item["tier"],
                "group or distance mismatch")
        model = predictions["rows"][token][FIT]
        shape = original.box(model, m["cam"])
        m["v19"] = shape
        m["evidence"]["v19"] = model.get("reason", "ok")
        if shape:
            review = model.get("review", {})
            roof = review.get("checks", {}).get("roof_evidence") if review.get("applied") is True else None
            require(roof in (None, "native", "line", "band", "unresolved"), "unknown height evidence")
            m["v19_evidence"] = dict(anchor_method=model["method"], anchor_roof=roof)
        result = row[FIT]
        if row["role"] == "empty":
            require(result == {"false": shape is not None}, "negative control mismatch")
            continue
        require(("rel_pct" in result) == (shape is not None) and
                ("truth" not in result or np.allclose(result["truth"][:3], m["ruler"])),
                "invalid estimate or reference")
        m["compare"]["v19"] = result
        item["v19_pass"] = bool(result["pass_sides"])
        item["v19_worst"] = max(result["rel_pct"][:3]) if shape else None
        if shape:
            require(np.allclose(result["estimate"][:3], shape["dims"]) and
                    np.allclose(result["estimate"][3], shape["volume_cm3"]),
                    "unrelated model and score")
    group = scores["summary"][FIT]
    for role in ("measured","earlier"):
        g = group[role]
        index["summary"][role]["v19"] = dict(
            candidates=g["outputs"], total=g["n"], false=group["false"], empty=6,
            pass_sides=g["sides"], pass_all=g.get("all5"), median_pct=g["median"])
    index["v19_digest"] = identity["fit_sha"][:12]
    index["v19_score"] = identity["score_sha"][:12]
    return index, packets


def load():
    identity, p, s = read_selected()
    originals, _, _ = original.comparison()
    return attach(*ground_history.load(), originals, identity, p, s)


class Catalog(guide_history.Catalog):
    def _read(self):
        try:
            state, packets = load()
        except Exception:
            traceback.print_exc()
            state, packets = dict(phase="unavailable", live=False), ()
        with self.lock:
            self.state, self.payload = state, packets
