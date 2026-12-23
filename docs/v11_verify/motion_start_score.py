"""Post-seal comparison of two full still solvers. Include every refusal."""
import argparse
import re
from collections import Counter, defaultdict
from dev_pixels import get, require, sha, store, np, Path
from motion_course_score import OUT, POS, TOTAL, TARGET, folder, target
from handling_stream import pose, scenario


def extent(k, t, cam):
    """True footprint in a virtual gravity-aligned view, for diagnosis only."""
    center, size, R, down, level, _ = pose(scenario(k, t))
    forward = np.cross([1., 0., 0.], down)
    signs = np.array([[-1., -1.], [-1., 1.], [1., -1.], [1., 1.]])
    points = center + (signs*size[:2]*.5) @ R[:, :2].T
    x = cam["fx"]*points[:, 0]/(points@forward)
    j = np.argmin(points@forward)
    short = min(x[j]-x.min(), x.max()-x[j])
    return dict(ratio=float(size[2]/level), side_px=float(short), width_px=float(np.ptp(x)),
                three_possible=bool(short>9. and np.ptp(x)>26.))


def result(pred, item, cam):
    ok = "dims" in pred
    out = dict(valid=ok, reason=pred.get("reason", "ok"))
    if item is None or not ok:
        return out
    true, z = item
    dims = np.asarray(pred["dims"], float)
    xyz = np.asarray(pred["xyz"], float)
    require(xyz.shape == dims.shape == (3,) and np.isfinite(xyz).all() and np.all(dims>0.), "invalid")
    p = dims/true["size"]
    distance = np.linalg.norm(xyz-[cam["baseline_mm"]*.5, 0., 0.])
    pct = 100.*abs(np.r_[p, p.prod(), distance/true["center_range"]]-1.)
    out.update(errors=pct.tolist(), all3=bool(max(pct[:3]) < TARGET[z]),
               all5=bool(max(pct) < TARGET[z]), gross=bool(max(pct[:3]) > 10.))
    return out


def totals(rows):
    pos = [v for v in rows if v["z"]]
    neg = [v for v in rows if not v["z"]]
    issues = dict(relative_too_low=sum(v["geo"]["ratio"] <= .15 for v in pos),
                  angular_too_small=sum(not v["geo"]["three_possible"] for v in pos),
                  sparse=sum(v["counts"].get("columns", 0)<8 for v in pos),
                  no_modes=sum(not v["counts"].get("modes") for v in pos),
                  no_pairs=sum(not v["counts"].get("proposals") for v in pos),
                  top=dict(Counter(v["counts"].get("top", "no_floor") for v in pos)),
                  sides=dict(Counter(v["counts"].get("facets", "no_floor") for v in pos)))
    def tally(method):
        ok = [v[method] for v in pos if v[method]["valid"]]
        return dict(expected=len(pos), given=len(ok), negative=len(neg), false=sum(v[method]["valid"] for v in neg),
                    all3=sum(v["all3"] for v in ok), all5=sum(v["all5"] for v in ok),
                    gross=sum(v["gross"] for v in ok),
                    med=np.median([v["errors"] for v in ok], 0).round(4).tolist() if ok else None)
    both = [v for v in pos if v["prior"]["valid"] and v["single"]["valid"]]
    return dict(issues=issues, single=tally("single"), prior=tally("prior"), common=len(both),
                common5=[sum(v[key]["all5"] for v in both) for key in ("single", "prior")],
                used=sum(v["used"] for v in pos))


def audit(fname):
    path = OUT / fname
    require(path.resolve(strict=True) == path and path.parent == OUT and
            re.fullmatch(r"start_course_\d{8}_\d{6}_\d{6}\.json", path.name), "unapproved path")
    digest = sha(path)
    raw = get(path)
    require(raw["synthetic"] and raw["development_only"] and raw["epoch"]==95 and
            raw["inputs"]["motion_start.py"]==sha(Path(__file__).with_name("motion_start.py")) and
            len(raw["rows"])==TOTAL, "experiment")
    rows = []
    for i, scene in enumerate(raw["rows"]):
        receipt = folder("Handle1")/("group_%02d"%i)/"summary.json"
        require(sha(receipt)==scene["receipt"] and scene["cam"]==get(receipt)["inputs"]["camera"],
                "wrong reference")
        for t, group in zip((15, 39), scene["trials"], strict=True):
            cam = scene["cam"]
            goal = target(i, t, False, cam)
            require(group["end"] == t and (goal is not None)==(i<POS), "phase")
            rows.append(dict(k=i, end=t, z=goal[1] if goal else None,
                        geo=extent(i, t, cam) if goal else None, counts=group["discovery"],
                        single=result(group["single"], goal, cam), prior=result(group["prior"], goal, cam),
                        used=bool(group["prior"].get("status", {}).get("used_reference"))))
    table = {"both":totals(rows)}
    for j in (15, 39):
        table[str(j)] = totals([v for v in rows if v["end"]==j])
    for z in TARGET:
        table[str(z)] = totals([v for v in rows if v["z"]==z])
    for label, t in table.items():
        def row(key):
            return tuple(t[key][k] for k in ("given", "all3", "all5", "gross", "false"))
        print(label, t["single"]["expected"], row("single"), row("prior"),
              t["common"], t["common5"], t["used"], *list(t["issues"].values())[:5])
    output = path.with_name(path.stem+"_report.json")
    require(not output.exists() and output.resolve()==output and sha(path)==digest, "seal changed")
    store(output, dict(development_only=True, synthetic=True, source=digest,
                       scorer=sha(Path(__file__)), tables=table, rows=rows))
    print(output.name, sha(output))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("receipt")
    audit(parser.parse_args().receipt)
