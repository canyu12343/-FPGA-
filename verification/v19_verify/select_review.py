"""Publish an explicit, reproducible *development* comparison to the local viewer."""
import argparse
from hashlib import sha256
import os
from pathlib import Path

from dev_roll import OUT, require
from dev_pixels import store, stamp
import grade
import review_catalog as review


def check(identity, predictions, scores):
    require(scores["grader"] == sha256(Path(grade.__file__).read_bytes()).hexdigest() and
            scores["runner"] == sha256(Path(__file__).with_name("precision_score.py").read_bytes()).hexdigest(),
            "unknown grading revision")
    items = grade.evaluate(predictions["rows"], predictions["methods"])
    require(items == scores["rows"], "grades cannot be reproduced")
    s = grade.report(items, [review.FIT])[review.FIT]
    require(s["false"] == scores["summary"][review.FIT]["false"] and all(
        all(v == scores["summary"][review.FIT][role][k] for k,v in s[role].items())
        for role in ("measured","earlier")), "summary cannot be reproduced")
    from geometry_v11.dashboard import encode
    ix, packets = review.attach(*review.ground_history.load(), review.original.comparison()[0],
                              identity, predictions, scores)
    require(ix["v19_digest"] == identity["fit_sha"][:12] and len(encode(ix)) > 0
            and all(len(encode(m)) <= 128000 and len(raw) == 640*480*7
                    for m,raw in packets), "viewer cannot carry these results")


def select(prediction, scores, activate=False):
    identity, p, s = review.linked(prediction, scores)
    check(identity, p, s)
    if activate:
        require(review.ACTIVE.resolve() == review.ACTIVE and
                identity == review.linked(prediction, scores)[0], "review changed during validation")
        scratch = OUT/("review_choice_"+stamp()+".json")
        store(scratch, identity)
        os.replace(scratch, review.ACTIVE)
        require(review.read_selected()[0] == identity, "review selection changed")
    print("Selected" if activate else "Checked", "27 development cases; no camera, no blind set",
          identity["fit_sha"][:12], identity["score_sha"][:12])


if __name__ == "__main__":
    cli = argparse.ArgumentParser()
    cli.add_argument("prediction")
    cli.add_argument("scores")
    cli.add_argument("--activate", action="store_true")
    select(**vars(cli.parse_args()))
