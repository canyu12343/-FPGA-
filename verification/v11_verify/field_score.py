"""Join immutable development predictions to the independently verified ruler log."""
import argparse
import csv
import re
from collections import Counter
from dev_pixels import Path, sha, stamp, store, get, require, np
from field_receipts import session, local
from field_predict import METHODS, versions
from field_terminal_score import metric, LIMITS
import field_terminal_score


def verify(base, prediction, audit, *, conditions=METHODS, prefix="field_models", archived_e97=False):
    require(re.fullmatch(re.escape(prefix)+r"_\d{8}_\d{6}_\d{6}\.json", prediction) and
            re.fullmatch(r"\d{8}_\d{6}_\d{6}", audit), "invalid report key")
    path = local(base/"diagnostics"/prediction)
    digest = sha(path)
    seal = get(local(path.with_suffix(".seal.json")))
    require(seal == dict(sha256=digest, methods=list(conditions)), "unsealed predictions")
    run = get(path)
    current = versions()
    if archived_e97:
        from e97_archive import same_core
        source_ok = same_core(run["versions"], current)
    else:
        source_ok = run["versions"] == current
    require(source_ok and run["methods"] == list(conditions) and
            run["development_only"] is True and run["blind_opened"] is False and
            run["accuracy_verified"] is False, "changed estimator or scope")
    index = local(base/"audit"/audit/"index.json")
    source = local(index.with_name("manifest_summary.csv"))
    meta = get(index)
    require(meta["measured_only"] is True and meta["blind_opened"] is False
            and meta["manifest"] == sha(source), "unverified measurements")
    with source.open("r", encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    require(all(r["split"] in ("dev_tune", "empty_ref") for r in rows), "wrong partition")
    data = {r["meta_sha256"]: r for r in rows}
    empty = {k for k, r in data.items() if r["split"] == "empty_ref"}
    require(len(data) == len(rows) and set(run["rows"]) == set(data)
            and sorted(empty) == run["blanks"] and len(empty) == meta["empty"]
            and len(data)-len(empty) == meta["verified_development"], "incomplete coverage")
    require(len({r["sensor_sha256"] for r in run["rows"].values()}) == len(data),
            "duplicate sensor payload")
    return data, run["rows"], empty, dict(prediction=prediction, prediction_sha=digest,
                                          audit=audit, index_sha=sha(index))


def summarize(scores, blanks, rows, key):
    entries = [r[key] for r in scores]
    valid = [e for e in entries if "estimate" in e]
    false = [k for k in sorted(blanks) if "dims" in rows[k][key]]
    val = dict(n=len(entries), candidates=len(valid), pass_all=sum(x["pass_all"] for x in valid),
               pass_sides=sum(x["pass_sides"] for x in valid), false_alarms=false,
               rejections=dict(Counter(x["reason"] for x in entries if "reason" in x)))
    if valid:
        err = np.array([s["rel_pct"] for s in valid])
        gap = abs(np.array([s["estimate"] for s in valid])-np.array([s["truth"] for s in valid]))
        val.update(median_pct=np.median(err, axis=0).tolist(),
                   p90_pct=np.percentile(err, 90, axis=0).tolist(),
                   mean_absolute=gap.mean(axis=0).tolist(),
                   worst_side_pct=float(np.max(err[:, :3])))
    return val


def format_numbers(values, decimals=2):
    return " / ".join(f"{x:.{decimals}f}" for x in values)


def render(report):
    n = len(report["scores"])
    b = report["empty_groups"]
    header = ["# 走廊双目计量开发回放", "",
              f"本机开发 {n} 组，空场 {b} 组。每组 8 对，盲测数据未读。"
              "这是同一开发集上的算法比较，不能估计未见场景精度。", "",
              "每个算法均以全部开发组为分母。拒测算失败。"
              "三边指长、宽、高，五项另含体积和相机中点至箱体中心的距离。"
              "每项相对误差均需严格小于本档门槛。", "",
              "内部工程门槛为 0.5 米 1%、1 米 1.5%、2 米 2%、3 米 3%。"
              "距离档按现场名义分组，计分距离使用当次尺量计算值。", "",
              "| 方法 | 输出 | 三边通过 | 五项通过 | 空场误报 | 有输出时各项中位绝对百分误差 L / W / H / V / R |",
              "|---|---:|---:|---:|---:|---|"]
    for name, s in report["summary"].items():
        med = format_numbers(s["median_pct"]) if "median_pct" in s else "无输出"
        header.append(f"| {name} | {s['candidates']}/{n} | {s['pass_sides']}/{n} | "
                      f"{s['pass_all']}/{n} | {len(s['false_alarms'])}/{b} | {med} |")
    header.extend(["", "## 组合方案逐组结果", "",
        "两立面法使用当前帧地面和经过独立配准检查的空场亮度。"
        "顶面法完全独立于空场。两种均可用且冲突时拒测。"
        "本表所有尺寸均为实验候选，真值只在封存预测之后用于计分。", "",
        "| 编号 | 档位 m | 物件 | 方法 | 尺量 L/W/H mm | 估算 L/W/H mm | 尺量与估算体积 cm³ | 尺量与估算中心距 mm | 绝对误差 % L/W/H/V/R |",
        "|---|---:|---|---|---|---|---|---|---|"])
    for row in report["scores"]:
        s = row["combined"]
        pre = f"| {row['id'][:9]} | {row['tier_mm']/1000:g} | {row['object']} | "
        if "reason" in s:
            header.append(pre+f"拒测 {s['reason']} | — | — | — | — | — |")
            continue
        ref, est = s["truth"], s["estimate"]
        header.append(pre+f"{row['method']} | {format_numbers(ref[:3],1)} | "
                      f"{format_numbers(est[:3],1)} | {ref[3]:.1f} / {est[3]:.1f} | "
                      f"{ref[4]:.1f} / {est[4]:.1f} | {format_numbers(s['rel_pct'])} |")
    header.extend(["", "## 复核", "", f"- 预测文件 `{report['prediction']}`",
                   f"- 预测文件 SHA-256 `{report['prediction_sha']}`",
                   f"- 尺量审计目录 `{report['audit']}`",
                   f"- 尺量索引 SHA-256 `{report['index_sha']}`",
                   "- 只读取已核验的开发组和合格空场。空场测试时从参考库移除被测组。"
                   "不读取私有分区，不改原始帧和尺量。", ""])
    return "\n".join(header)


def score(folder, prediction, audit):
    base = session(folder)
    data, rows, empty, provenance = verify(base, prediction, audit)
    scores = []
    for k, row in data.items():
        if k in empty:
            continue
        sample = rows[k]
        scores.append(dict(id=k, object=row["box_id"], tier_mm=int(row["dist_tier_mm"]),
                           method=sample["combined"].get("method"),
                           **{key: metric(row, sample[key]) for key in METHODS}))
    scores.sort(key=lambda r: (r["tier_mm"], r["object"], r["id"]))
    report = dict(**provenance, accuracy_verified=False, development_only=True, blind_opened=False,
                  score_source=sha(Path(__file__)), metric_source=sha(Path(field_terminal_score.__file__)),
                  fields=["length_mm", "width_mm", "height_mm", "volume_cm3", "rig_range_mm"],
                  limits_pct=LIMITS, empty_groups=len(empty), scores=scores,
                  summary={key: summarize(scores, empty, rows, key) for key in METHODS})
    path = local(base/"diagnostics"/("field_scores_"+stamp()+".json"))
    digest = store(path, report)
    md = local(path.with_suffix(".md"))
    with md.open("x", encoding="utf-8-sig", newline="\n") as stream:
        stream.write(render(report))
    for name, s in report["summary"].items():
        print(name, s["candidates"], s["pass_sides"], s["pass_all"], len(s["false_alarms"]),
              format_numbers(s.get("median_pct", [])))
    print(path.name, digest)
    return report


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder")
    cli.add_argument("prediction")
    cli.add_argument("audit")
    score(**vars(cli.parse_args()))
