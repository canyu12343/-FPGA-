"""Evaluate predictions after the unlabelled run. All groups remain in counts."""
import argparse
from collections import Counter
import re
from pathlib import Path

from motion_outline import inputs, OUT
from motion_start_score import target, result, TOTAL, folder, TARGET
from dev_pixels import require, sha, store, get, np
import field_lab_score as lab
import studio_history as history


METHODS = ("coarse", "refined")


def candidate(trial, method, cam):
    if "reason" in trial:
        return dict(reason=trial["reason"])
    item = trial[method]
    if "reason" in item:
        return dict(reason=item["reason"])
    require(np.isfinite(item["dims"]+item["xyz"]).all() and min(item["dims"])>0. and
            item["xyz"][2]>0 and len(item["dims"])==len(item["xyz"])==3, "geometry")
    return dict(item, volume_cm3=float(np.prod(item["dims"])*.001),
                rig_range_mm=float(np.linalg.norm(np.asarray(item["xyz"])-[cam["baseline_mm"]*.5,0.,0.])))


def simulated(run):
    items = run["observations"]
    require(run["epoch"]==95 and run["synthetic"] and len(items)==TOTAL, "missing E95")
    rows = []
    for i, scene in enumerate(items):
        receipt = folder("Handle1")/("group_%02d"%i)/"summary.json"
        require(sha(receipt)==scene["receipt"] and get(receipt)["inputs"]["camera"]==scene["cam"], "input")
        for end, a in zip((15,39), scene["trials"], strict=True):
            cam = scene["cam"]
            require(end==a["end"],"window")
            expected = target(i, end, False, cam)
            metrics = {k:result(candidate(a,k,cam),expected,cam) for k in METHODS}
            rows.append(dict(group=i,end=end,z=expected[1] if expected else None,**metrics))
    totals = {}
    for z in [*TARGET,None]:
        for method in METHODS:
            subset = [r[method] for r in rows if r["z"] and (z is None or r["z"]==z)]
            neg = [r[method] for r in rows if not r["z"]]
            valid = [r for r in subset if r["valid"]]
            err = np.array([r["errors"] for r in valid])
            t = dict(expected=len(subset), given=len(valid), negative=len(neg),
                     false=sum(v["valid"] for v in neg), rejected=dict(Counter(
                         r["reason"] for r in subset if not r["valid"])),
                     all3=sum(v["all3"] for v in valid), all5=sum(v["all5"] for v in valid),
                     gross=sum(v["gross"] for v in valid),
                     p50=np.median(err,0).round(3).tolist() if valid else [],
                     p90=np.percentile(err,90,axis=0).round(3).tolist() if valid else [])
            totals[str(z or "all")+"_"+method] = t
            print(z or "all",method,t["given"],t["all3"],t["all5"],t["gross"],t["false"],t["p50"])
    return totals, rows


def field(run):
    items = run["observations"]
    mode = "field_outline_replay.py" if "roster" in run else "field_outline.py"
    require(run["epoch"]==97 and not run["blind_opened"] and not run["accuracy_verified"] and
            run["driver"]==sha(Path(__file__).with_name(mode)), "wrong study")
    if "roster" in run:
        require(run["roster"]==sha(Path(__file__).with_name("joint_predict.py")) and
                Counter(v["references"] for v in items.values())=={3:11, 6:10, 5:6}, "reference bank")
    _, archive, early, table, sizes, empty, _ = lab.verify(
        history.SESSION, history.PREDICTIONS, history.AUDIT, history.PRIOR, history.TRANSFER)
    require(len(archive)==len(items)==27 and set(items)=={k[:7] for k in archive},"incomplete E97")
    rows, negatives = [], []
    for key, original in archive.items():
        rec = items[key[:7]]
        require(rec["digest"]==original["sensor_sha256"], "sensor")
        values = {k:candidate(rec["trial"],k,rec["cam"]) for k in METHODS}
        if key in empty:
            negatives.append(values)
            continue
        if key in early:
            tier, obj, _ = early[key]["key"]
            result = {k:lab.dimensional(tier,sizes[obj],v) for k,v in values.items()}
            role = "earlier"
        else:
            tier = int(table[key]["dist_tier_mm"])
            result = {k:lab.score_item(table[key],v) for k,v in values.items()}
            role = "measured"
        for k in result:
            for f in ("estimate","truth"):
                result[k].pop(f,None)
        # Retain only errors in the output. Aggregate against a marker for acceptance.
        rows.append(dict(partition=role,tier_mm=tier,tag=key[:7],**result))
    require(len(rows)==21 and len(negatives)==6, "roster")
    totals = {}
    for role in ("measured","earlier"):
        for k in METHODS:
            subset = [r[k] for r in rows if r["partition"]==role]
            good = [r for r in subset if "rel_pct" in r]
            t = dict(expected=len(subset), given=len(good), negative=len(negatives),
                     false=sum("dims" in r[k] for r in negatives),
                     rejected=dict(Counter(r["reason"] for r in subset if "reason" in r)),
                     all3=sum(r["pass_sides"] for r in good),
                     all5=sum(r["pass_all"] for r in good) if role=="measured" else None,
                     gross=sum(max(r["rel_pct"][:3])>10. for r in good),
                     p50=np.median([r["rel_pct"] for r in good],axis=0).round(3).tolist() if good else [])
            totals[role+"_"+k] = t
            print(role,k,t)
    return totals,rows


def score(name):
    require(re.fullmatch(r"contour_(course|field)_\d{8}_\d{6}_\d{6}\.json",name),"name")
    path = OUT/name
    require(path.resolve(strict=True)==path,"path")
    digest = sha(path)
    run = get(path)
    require(run["inputs"]==inputs() and run["development_only"],"wrong solver")
    totals, rows = (simulated if name.startswith("contour_course_") else field)(run)
    dest = path.with_name(path.stem+"_report.json")
    require(not dest.exists() and dest.resolve()==dest and sha(path)==digest, "seal")
    store(dest,dict(inputs=digest, totals=totals, rows=rows, epoch=run["epoch"],
                    development_only=True, scorer=sha(Path(__file__))))
    print(dest.name,sha(dest))


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("receipt")
    score(parser.parse_args().receipt)
