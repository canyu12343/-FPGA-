"""Score previously sealed positions. All initial failures and gaps count.

Fixture ground truth is accessed here, after the unlabelled experiment.
We never score a centre as three new measurements.
"""
import argparse
import re
from collections import Counter, defaultdict
from motion_course_score import OUT, marker, POS, TOTAL, TARGET, target
from dev_pixels import get, sha, store, Path, require, np
from geometry_v11.joint import pose_witness


def checked(path):
    require(path.parent == OUT and path.resolve(strict=True) == path and
            re.fullmatch(r"pose_course_\d{8}_\d{6}_\d{6}\.json", path.name), "path")
    run = get(path)
    require(run["synthetic"] and run["development_only"] and len(run["profiles"]) == TOTAL and
            run["driver"] == sha(Path(__file__).with_name("motion_pose_check.py")) and
            run["algorithm"] == sha(Path(pose_witness.__file__)), "changed run")
    p = OUT / run["seed_file"]
    seeds = marker(p)
    require(sha(p) == run["parent"], "seed digest")
    for profiles, seed in zip(run["profiles"], seeds["rows"], strict=True):
        for data, (begin, name) in zip(profiles, [(16, "initial"), (40, "rest")], strict=True):
            seq = data["rows"]
            require([x["index"] for x in seq] == list(range(begin, begin+len(seq))) and
                    len(seq) <= 42-begin, "gap")
            if "xyz" not in seed[name]:
                require(not seq and data["reason"] == "no_initialization", "missing seed")
            if seq and "xyz" not in seq[-1]:
                require(seq[-1]["reason"] and data["reason"] == seq[-1]["reason"], "wrong refusal")
            else:
                require((not seq and data["reason"]) or
                        (len(seq) == 42-begin and not data["reason"]), "truncation")
            for x in seq:
                if "xyz" in x:
                    xyz = np.asarray(x["xyz"], float)
                    require(x.get("position_only") is True and x.get("inherited_dimensions") is True and
                            x.get("accuracy_verified") is False and not set(x).intersection(
                            {"dims", "volume", "box", "corners", "volume_cm3"}) and
                            xyz.shape == (3,) and np.isfinite(xyz).all() and xyz[2] > 0 and
                            np.isfinite(x["ms"]) and x["ms"] >= 0, "bad output")
                else:
                    require(x is seq[-1] and "reason" in x, "resume after stop")
    return run, seeds


def summarize(seq):
    positive = [r for r in seq if r["yes"]]
    hits = [r for r in positive if r["ok"]]
    def pct(field):
        return np.round(np.percentile([r[field] for r in hits], [50, 90, 100]), 4).tolist() if hits else None
    return dict(expected=len(positive), given=len(hits), missed=len(positive)-len(hits),
                range_pass=sum(int(r["range_pass"]) for r in hits),
                center_pass=sum(int(r["center_pass"]) for r in hits),
                negative=len(seq)-len(positive), false=sum(not r["yes"] and r["ok"] for r in seq),
                attempted_negative=sum(not r["yes"] and r["attempted"] for r in seq),
                xyz_mm=pct("error"), range_percent=pct("range_error"), success_ms=pct("ms"),
                failures=dict(Counter(r["reason"] for r in positive if not r["ok"])))


def score(filename):
    path = OUT / filename
    run, seeds = checked(path)
    digest = sha(path)
    measures = defaultdict(list)
    retained = 0
    for k, pair in enumerate(run["profiles"]):
        source = seeds["rows"][k]
        cam = source["cam"]
        for begin, data in zip((16, 40), pair, strict=True):
            indexes = {x["index"]: x for x in data["rows"]}
            if begin == 16 and k < POS:
                retained += int(all("xyz" in indexes.get(j, {}) for j in range(16, 32)))
            for j in range(begin, 42):
                name = ("new_clear" if begin == 40 else
                        "moving" if j < 32 else "still" if j < 40 else "old_clear")
                wanted = target(k, j, False, cam)
                x = indexes.get(j, {})
                row = dict(group=k, index=j, yes=wanted is not None, ok="xyz" in x, attempted=j in indexes)
                if wanted:
                    truth, z = wanted
                    row["distance"] = z
                    if "xyz" in x:
                        xyz = np.array(x["xyz"])
                        err = float(np.linalg.norm(xyz-truth["center"]))
                        dist = np.linalg.norm(xyz-[cam["baseline_mm"]*.5, 0., 0.])
                        pct = float(abs(100.*(dist/truth["center_range"]-1.)))
                        row.update(error=err, ms=x["ms"], range_error=pct,
                                   range_pass=pct < TARGET[z],
                                   center_pass=bool(100.*err/truth["center_range"] < TARGET[z]))
                    else:
                        row["reason"] = data["reason"] or "unavailable"
                measures[name].append(row)
    totals = {k:summarize(v) for k,v in measures.items()}
    bins = {str(z):summarize([r for r in measures["moving"] if r.get("distance")==z]) for z in TARGET}
    require(totals["moving"]["expected"] == POS*16 and totals["still"]["expected"] == POS*8 and
            all(b["expected"] == POS*16//len(TARGET) for b in bins.values()) and
            all(totals[k]["negative"] == 2*TOTAL for k in ("old_clear", "new_clear")) and
            digest == sha(path), "incomplete")
    output = path.with_name(path.stem+"_report.json")
    require(output.resolve() == output and not output.exists(), "output path")
    store(output, dict(synthetic=True, development_only=True, position_only=True, source=digest,
                       scorer=sha(Path(__file__)), parent=run["parent"], retained=retained, totals=totals,
                       by_distance=bins, rows=dict(measures)))
    for label, v in {**totals, **bins}.items():
        print(label, v["given"], v["expected"], v["range_pass"], v["center_pass"],
              v["xyz_mm"], v["success_ms"], "false/attempted", v["false"], v["attempted_negative"])
    print("whole moving paths", retained, "of", POS)
    print(output.name, sha(output))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("receipt")
    score(parser.parse_args().receipt)
