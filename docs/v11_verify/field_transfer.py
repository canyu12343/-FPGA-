"""Development transfer to the earlier corridor session. Never score nominal range."""
import argparse
import re
from dev_pixels import get, store, sha, stamp, np, cv2, Path, require
from field_receipts import session, local
from field_registration import bursts
from field_predict import versions, evaluate, wall, METHODS
from field_terminal_score import LIMITS
from hallway_replay import groups


def predict(folder):
    # Only the original session has this capture layout. Input verification in
    # groups() excludes non-static packets before reading their native payloads.
    base = session(folder)
    require(local(base/"field_index.json").is_file(), "not the initial field format")
    cv2.setNumThreads(1)
    sources = versions()
    bank = {k: wall.Background(f, cam) for k, f, cam in bursts(base, "empty_ref")}
    rows = {}
    for key, frames, cam in groups(folder):
        require(key not in rows, "duplicate exposure")
        rows[key] = evaluate(frames, cam, [v for k, v in bank.items() if k != key])
        print(key[:9], rows[key]["combined"].get("method", "declined"), flush=True)
    require(len(rows) > len(bank) > 0 and versions() == sources, "incomplete or changed source")
    dst = local(base/"diagnostics"/("transfer_"+stamp()+".json"))
    digest = store(dst, dict(versions=sources, runner=sha(Path(__file__)), rows=rows,
                              references=sorted(bank), range_scored=False))
    store(dst.with_suffix(".seal.json"), dict(sha256=digest))
    print(dst.name, digest)


def score(folder, prediction):
    require(re.fullmatch(r"transfer_\d{8}_\d{6}_\d{6}\.json", prediction), "invalid prediction")
    base = session(folder)
    f = local(base/"diagnostics"/prediction)
    require(get(local(f.with_suffix(".seal.json"))) == dict(sha256=sha(f)), "changed prediction")
    a = get(f)
    require(a["runner"] == sha(Path(__file__)) and a["versions"] == versions(), "changed source")
    idx = local(base/"field_index.json")
    info = get(idx)
    require(info["blind_opened"] is False and info["nominal_distance_only"] is True and
            info["use"] == "local_development_evaluation_only", "wrong partition")
    targets = {q["meta"]: q for q in info["rows"] if q["status"] in ("standard", "extra")}
    empty = sorted(q["meta"] for q in info["rows"] if q["status"] == "reference")
    require(a["references"] == empty and set(a["rows"]) == set(targets) | set(empty)
            and not any(q["can_score_range"] for q in targets.values()), "unexpected groups")
    values = {}
    for key, row in targets.items():
        tier, name, _ = row["key"]
        ref = np.asarray(info["dimensions_mm"][name], float)
        require(ref.shape == (3,) and np.all(ref > 0.), "missing size")
        sample = dict(tier_mm=tier, object=name)
        for tag in METHODS:
            output = a["rows"][key][tag]
            if "reason" in output:
                sample[tag] = dict(reason=output["reason"], pass_sides=False)
                continue
            error = 100.*abs(np.asarray(output["dims"])/ref-1.)
            require(np.isfinite(error).all(), "nonphysical dimension")
            sample[tag] = dict(rel_pct=error.tolist(), pass_sides=bool(max(error) < LIMITS[tier]))
        values[key] = sample
    summary = {tag: dict(candidates=sum("rel_pct" in v[tag] for v in values.values()),
                         pass_sides=sum(v[tag]["pass_sides"] for v in values.values()),
                         false_alarms=sum("dims" in a["rows"][k][tag] for k in empty))
               for tag in METHODS}
    dest = local(base/"diagnostics"/("transfer_score_"+stamp()+".json"))
    sig = store(dest, dict(prediction=sha(f), index=sha(idx), scores=values, counts=summary,
                           eligible=len(values), empty=len(empty), range_scored=False))
    print(summary)
    print(dest.name, sig)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder")
    p.add_argument("--score", metavar="SEALED_PREDICTION")
    args = p.parse_args()
    if args.score:
        score(args.folder, args.score)
    else:
        predict(args.folder)
