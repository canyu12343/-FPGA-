"""Score verified developer results, never nominal range. No sensor reads or live inference."""
import argparse
import re
from collections import Counter
import field_lab_predict as lab
import field_transfer
import field_score as previous
from field_terminal_score import LIMITS, metric
from dev_pixels import get, sha, Path, np, store, stamp, require
from field_receipts import local, session


METHODS = ("prior", *lab.METHODS)
TITLES = dict(prior="首轮组合", single="原实时内核", lines="单帧双目轮廓",
              walls="两侧面", top="正面与顶面", combined="独立核对",
              scale="棋盘等比例假设", offset="棋盘零点假设")


def score_item(truth, estimate):
    goal = metric(truth, estimate)
    if "estimate" in goal:
        goal["signed_pct"] = (100.*(np.array(goal["estimate"])/goal["truth"]-1.)).tolist()
    return goal


def dimensional(tier, truth, estimate):
    if "reason" in estimate:
        return dict(reason=estimate["reason"], pass_sides=False)
    pred = np.array([*estimate["dims"], estimate["volume_cm3"]], float)
    target = np.array([*truth, np.prod(truth)/1000.], float)
    require(target.shape == pred.shape == (4,) and np.isfinite([pred, target]).all()
            and np.min([pred, target]) > 0., "invalid earlier measurement")
    bias = (pred/target-1.)*100.
    return dict(truth=target.tolist(), estimate=pred.tolist(), signed_pct=bias.tolist(),
                rel_pct=abs(bias).tolist(), pass_sides=bool(max(abs(bias[:3])) < LIMITS[tier]))


def summarized(rows, empty, tag):
    values = [v[tag] for v in rows]
    valid = [v for v in values if "estimate" in v]
    error = np.array([v["rel_pct"] for v in valid])
    result = dict(total=len(values), candidates=len(valid),
                  pass_sides=sum(bool(v.get("pass_sides")) for v in valid),
                  rejected=dict(Counter(v["reason"] for v in values if "reason" in v)),
                  false=sum("dims" in v[tag] for v in empty), empty=len(empty))
    if all(v["partition"] == "measured" for v in rows):
        result["pass_all"] = sum(v["pass_all"] for v in valid)
    if valid:
        result.update(median_pct=np.median(error, axis=0).tolist(),
                      p90_pct=np.percentile(error, 90, axis=0).tolist(),
                      worst_side_pct=float(np.max(error[:, :3])))
    return result


def fmt(nums, digits=2):
    return " / ".join(f"{n:.{digits}f}" for n in nums) or "—"


def render(report):
    out = ["# 走廊实拍实物验收", "", "仅开发样本。共用同一批原生帧。独立盲测未打开。遮挡、无输出计入分母。"
           "误差中位数只对各自可输出的样本统计。两组有相同的实物，不能当作独立泛化验证。", "",
           "内部逐项阈值为半米 1%、1 米 1.5%、2 米 2%、3 米 3%，均取严格小于。"
           "五项包括长、宽、高、体积、双目中点至箱心的距离。第一批仅评尺寸和体积。"
           "原实时内核取最后一帧，回放仅测试像素处理，不代表原板定位已放行。", "",
           "等比例和零点是基于独立棋盘核查的敏感度假设。未修改板上标定。"]
    for group, title in (("measured", "尺量组"), ("earlier", "早期机位")):
        out += ["", "## "+title, "", "| 方法 | 输出 | 三边过线 | 五项过线 | 空场误报 | 中位绝对误差 % |",
                "|---|---|---|---|---|---|"]
        for tag, a in report["summary"][group].items():
            out.append(f"| {TITLES[tag]} | {a['candidates']}/{a['total']} | {a['pass_sides']} | "
                       f"{a.get('pass_all','—')} | {a['false']}/{a['empty']} | {fmt(a.get('median_pct', []))} |")
        out += ["", "| 档位与编号 | 途径 | 尺量三边 mm | 估计三边 mm | 三边、体积及可用的距离误差 % |",
                "|---|---|---|---|---|"]
        for row in report["rows"]:
            if row["partition"] != group:
                continue
            a = row["combined"]
            out.append(f"| {row['tier_mm']} · {row['id'][:7]} | {row['route']} | {fmt(row['sides_mm'],1)} | "
                       f"{fmt(a.get('estimate',[])[:3],1)} | {fmt(a.get('rel_pct', []))} |")
    out += ["", "## 追溯", "", f"- 预测文件 `{report['inputs']['prediction']}`",
            f"- 预测文件 SHA-256 `{report['inputs']['digest']}`",
            "- 校验输出、时间、证据与每个样本各方法的有符号误差保存在同目录 JSON 中。", ""]
    return "\n".join(out)


def verify(folder, prediction, audit, prior, earlier_prior, *, archived_e97=False):
    require(re.fullmatch(r"corridor_lab_\d{8}_\d{6}_\d{6}\.json", prediction), "bad file key")
    base = session(folder)
    path = local(base/"diagnostics"/prediction)
    run = get(path)
    digest = sha(path)
    if archived_e97:
        from e97_archive import same_core, same_lab
        sources_ok = same_lab(run["sources"], lab.versions())
    else:
        sources_ok = run["sources"] == lab.versions()
    require(get(local(path.with_suffix(".seal.json"))) == dict(sha256=digest, methods=list(lab.METHODS))
            and run["methods"] == list(lab.METHODS) and sources_ok
            and run["development_only"] is True and not run["blind_opened"] and
            run["accuracy_verified"] is False, "incomplete seal or changed source")
    prior_table, orig, empty, provenance = previous.verify(base, prior, audit, archived_e97=archived_e97)
    other = session(run["earlier"])
    require(re.fullmatch(r"transfer_\d{8}_\d{6}_\d{6}\.json", earlier_prior), "bad earlier id")
    p = local(other/"diagnostics"/earlier_prior)
    old = get(p)
    versions = lab.first.versions()
    earlier_ok = same_core(old["versions"], versions) if archived_e97 else old["versions"] == versions
    require(get(local(p.with_suffix(".seal.json"))) == dict(sha256=sha(p)) and
            old["runner"] == sha(Path(field_transfer.__file__)) and earlier_ok
            and old["range_scored"] is False, "changed earlier source")
    idx = local(other/"field_index.json")
    info = get(idx)
    require(info["blind_opened"] is False and info["nominal_distance_only"] is True
            and info["use"] == "local_development_evaluation_only", "not a development partition")
    early = {q["meta"]: q for q in info["rows"] if q["status"] in ("standard", "extra")}
    early_empty = sorted(q["meta"] for q in info["rows"] if q["status"] == "reference")
    require(all(not v["can_score_range"] for v in early.values())
            and run["refs"] == sorted(empty) and run["earlier_refs"] == old["references"] == early_empty
            and set(early_empty) <= empty and set(old["rows"]) == set(early) | set(early_empty)
            and not set(early).intersection(orig), "not comparable development inputs")
    index = {k: "earlier" for k in early}
    index.update({k: "empty" if k in empty else "measured" for k in orig})
    all_rows = run["rows"]
    require(run["branches"] == index and set(all_rows) == set(index), "dropped records")
    require(len({row["sensor_sha256"] for row in all_rows.values()}) == len(index), "duplicate sensor run")
    for k, row in all_rows.items():
        source = orig[k] if k in orig else old["rows"][k]
        require(row["sensor_sha256"] == source["sensor_sha256"], "sensor hash mismatch")
        row["prior"] = source["combined"]
    inputs = dict(prediction=prediction, digest=digest, measured=provenance, earlier_hash=sha(p),
                  earlier_index=sha(idx), scoring_sha=sha(Path(__file__)))
    return base, all_rows, early, prior_table, info["dimensions_mm"], empty, inputs


def score(folder, prediction, audit, prior, earlier_prior):
    base, items, early, table, dimensions, empty, inputs = verify(
        folder, prediction, audit, prior, earlier_prior)
    rows = []
    for key, record in items.items():
        if key in empty:
            continue
        if key in early:
            tier, obj, _ = early[key]["key"]
            truth = dimensions[obj]
            scores = {tag: dimensional(tier, truth, record[tag]) for tag in METHODS}
            role = "earlier"
        else:
            row = table[key]
            tier, obj = int(row["dist_tier_mm"]), row["box_id"]
            truth = [float(row[c+"_mm"]) for c in "LWH"]
            scores = {tag: score_item(row, record[tag]) for tag in METHODS}
            role = "measured"
        val = record["combined"]
        rows.append(dict(id=key, partition=role, tier_mm=tier, object=obj, sides_mm=truth,
                         route=val.get("method", val.get("reason")), ms=val["ms"], **scores))
    rows.sort(key=lambda x: (x["partition"], x["tier_mm"], x["id"]))
    summary = {}
    for role in ["measured", "earlier"]:
        part = [r for r in rows if r["partition"] == role]
        controls = [items[k] for k in sorted(empty)]
        summary[role] = {key: summarized(part, controls, key) for key in METHODS}
        for tag, s in summary[role].items():
            print(role, tag, s["candidates"], s["pass_sides"], s.get("pass_all"), s["false"],
                  fmt(s.get("median_pct", [])))
    report = dict(summary=summary, rows=rows, limits=LIMITS, inputs=inputs, blind_opened=False,
                  development_only=True, accuracy_verified=False)
    out = local(base/"diagnostics"/("corridor_compare_"+stamp()+".json"))
    sig = store(out, report)
    with local(out.with_suffix(".md")).open("x", encoding="utf-8-sig", newline="\n") as file:
        file.write(render(report))
    print(out.name, sig)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for key in ("folder", "prediction", "audit", "prior", "earlier_prior"):
        p.add_argument(key)
    score(**vars(p.parse_args()))
