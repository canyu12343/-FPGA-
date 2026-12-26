"""Post-seal scoring for precision_benchmark, never imported by acquisition."""
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path

import dev_roll as d
import grade
from precision_benchmark import source
from field_terminal_score import LIMITS


def local_limits(records):
    """A necessary bound from the original 1.08 per-side trust region.

    This uses labels only after the predictions have been frozen. Even a
    perfect *local* algorithm cannot close a larger multiplicative gap.
    """
    result = {}
    for role in ("measured", "earlier"):
        group = [r for r in records if r["role"] == role]
        bounds = []
        for row in group:
            if "signed_pct" not in row["auto"]:
                continue
            scale = 1.+d.np.asarray(row["auto"]["signed_pct"][:3])/100.
            lower = 100.*max(0., max(scale/1.08-1.), max(1.-scale*1.08))
            if lower >= LIMITS[row["tier"]]:
                bounds.append(float(lower))
        absent = sum("signed_pct" not in r["auto"] for r in group)
        result[role] = dict(n=len(group), missing=absent, out_of_reach=len(bounds),
                            minimum_worst_side_errors=sorted(bounds),
                            ceiling=len(group)-absent-len(bounds))
        print(role, "local ceiling", result[role]["ceiling"], "/", len(group),
              "missing", absent, "unreachable lower bounds", d.np.round(sorted(bounds), 3))
    return result


def main(seal, *, details=False):
    pack = d.read(seal)
    d.require(pack.get("type") == "precision_predictions" and pack["development_only"]
              and not pack["blind"] and not pack["board"] and not pack["accuracy_verified"],
              "wrong evaluation source")
    d.require(pack["source"] == source(), "source changed after prediction")
    measured, methods = pack["rows"], pack["methods"]
    expected = ["auto", "six", "refine"]
    if pack["reference_count"]:
        d.require(pack["reference_count"] == 6, "unknown empty bank")
        expected.extend(("with_reference", "reference_refine"))
    d.require(methods == expected, "missing branch")
    rows = grade.evaluate(measured, methods)
    if pack["reference_count"]:
        for row in rows:
            size = measured[row["source"]]["reference_trace"]["bank_size"]
            d.require(size == (5 if row["role"] == "empty" else 6), "invalid leave-one-out")
    scores = grade.report(rows, methods, details=details)
    for method in methods:
        for role in ("measured", "earlier"):
            good = [max(item[method]["rel_pct"][:3]) for item in rows
                    if item["role"] == role and "rel_pct" in item[method]]
            scores[method][role]["worst_side_quantiles"] = d.summary(good)
    report = dict(type="precision_development_score",
                  source=sha256(d.path(seal).read_bytes()).hexdigest(),
                  grader=sha256(Path(grade.__file__).read_bytes()).hexdigest(),
                  runner=sha256(Path(__file__).read_bytes()).hexdigest(),
                  summary=scores, local_limits=local_limits(rows), rows=rows, development_only=True,
                  blind=False, board=False, accuracy_verified=False)
    d.save("precision_scores", report)
    d.require(not any(v["false"] for v in scores.values()), "false empty model")


if __name__ == "__main__":
    cli = ArgumentParser()
    cli.add_argument("seal")
    cli.add_argument("--details", action="store_true")
    args = cli.parse_args()
    main(args.seal, details=args.details)
