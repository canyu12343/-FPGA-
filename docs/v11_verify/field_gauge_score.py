"""Compare competing metrology hypotheses, retaining every rejection in scoring."""
import argparse
from field_score import get, verify, session, local, require, stamp, store, sha, Path
from field_score import summarize, format_numbers, metric
import field_gauges as runner


def score(folder, prediction, audit):
    base = session(folder)
    data, samples, empty, proof = verify(base, prediction, audit, conditions=runner.CONDITIONS,
                                         prefix="field_gauges")
    model = get(local(base/"diagnostics"/prediction))
    require(model["runner"] == sha(Path(runner.__file__)), "changed experiment")
    rows = []
    for key, row in data.items():
        if key in empty:
            continue
        rows.append(dict(id=key, tier_mm=int(row["dist_tier_mm"]),
                         **{name: metric(row, samples[key][name]) for name in runner.CONDITIONS}))
    common = [s for s in rows if all("estimate" in s[k] for k in runner.CONDITIONS)]
    stats = {}
    for k in runner.CONDITIONS:
        full = summarize(rows, empty, samples, k)
        paired = summarize(common, empty, samples, k)
        stats[k] = dict(full=full, common=paired)
        print(k, full["candidates"], full["pass_all"], len(full["false_alarms"]),
              format_numbers(full.get("median_pct", [])), "common", len(common),
              format_numbers(paired.get("median_pct", [])))
    path = local(base/"diagnostics"/("gauge_scores_"+stamp()+".json"))
    digest = store(path, dict(**proof, summary=stats, scores=rows,
                              checker=model["checkerboard"], scope="sensitivity_only",
                              score_source=sha(Path(__file__)), active_profile_changed=False))
    print(path.name, digest)
    return stats


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder")
    parser.add_argument("prediction")
    parser.add_argument("audit")
    score(**vars(parser.parse_args()))
