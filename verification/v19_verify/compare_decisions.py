"""Compare two sealed 27-group development replays without exposing dimensions or images."""
import argparse
from hashlib import sha256
import re

from dev_roll import np, path, read, require, save


def load(prediction, score):
    for name, stem in ((prediction, "predictions"), (score, "scores")):
        require(re.fullmatch(r"precision_"+stem+r"_\d{8}_\d{6}_\d{6}\.json", name), "bad record")
    p, s = read(prediction), read(score)
    require(p["type"] == "precision_predictions" and s["type"] == "precision_development_score"
            and p["methods"] == ["auto", "six", "refine", "with_reference", "reference_refine"]
            and s["source"] == sha256(path(prediction).read_bytes()).hexdigest()
            and len(p["rows"]) == len(s["rows"]) == 27
            and set(p["rows"]) == {r["source"] for r in s["rows"]}, "incompatible archive")
    for item in (p, s):
        require(item["development_only"] and item["blind"] is False and item["board"] is False
                and item["accuracy_verified"] is False, "development comparisons only")
    return p, s


def compare(a, b):
    before, after = a[0], b[0]
    require(a[1]["rows"] == b[1]["rows"] and a[1]["summary"] == b[1]["summary"]
            and a[1]["grader"] == b[1]["grader"] and a[1]["runner"] == b[1]["runner"],
            "scorer, decision or metric changed")
    count = 0
    models = 0
    for branch in before["methods"]:
        for token in before["rows"]:
            x = before["rows"][token][branch]
            y = after["rows"][token][branch]
            fields = ("dims", "xyz", "corners", "left", "right", "reason", "volume_cm3", "rig_range_mm")
            require(all((f in x)==(f in y) and x.get(f)==y.get(f) for f in fields),
                    "corner, projection, rejection or size changed in "+branch)
            if "dims" in x:
                require(all(f in x for f in fields if f!="reason"), "partial cuboid")
                models += 1
            else:
                require("reason" in x, "missing decision")
            count += 1
    def time_ms(group):
        return np.round(np.percentile([r["trace"]["ms"] for r in group["rows"].values()], [50,95]), 3).tolist()
    return dict(equal=count, models=models, refused=count-models, before_ms=time_ms(before), after_ms=time_ms(after),
                paired_timing=False, accuracy_verified=False, blind=False, board=False, images=False)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("names", nargs=4, metavar="RECORD", help="old prediction, old score, new prediction, new score")
    names = p.parse_args().names
    report = compare(load(*names[:2]), load(*names[2:]))
    print("Identical development decisions", report)
    save("same_decisions", dict(report, inputs=[sha256(path(name).read_bytes()).hexdigest() for name in names]))
