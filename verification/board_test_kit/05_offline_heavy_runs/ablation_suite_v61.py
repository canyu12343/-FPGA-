#!/usr/bin/env python3
"""
ablation_suite_v61.py — 集创赛答辩级全面消融实验套件 (A6)

在统一的 4 距离 × 3 光照（12 组标准工况 + 多姿态样本）上系统量化对比：
  1. 视差位宽与 ZNCC11 精化消融：
       - VGA (640x480) D64 Q4 (无 ZNCC)
       - 960x540 D96 Q6 (有 ZNCC11)
       - 720p (1280x720) D96 Q4 (无 ZNCC)
       - 720p (1280x720) D96 Q6 (无 ZNCC)
       - 720p (1280x720) D96 Q6 + ZNCC11 (单帧主力版)
  2. 8 帧静态匹配前融合消融 (P2.1 static_pair_accum_v6 硬件语义精确对齐：(sum+4)>>3)：
       - 720p D96 Q6 + ZNCC11 + 8 帧静态融合 (独立噪声实现 8 帧累加平均，重点对比弱光与 3m 误差降幅!)
  3. 计量后端对比：v5_baseline vs joint_H vs v61_full

全部零真值泄漏，输出 publication-ready CSV 与 Markdown 汇总表。
"""
import argparse
import csv
import json
import os
import site
import sys
import time
from pathlib import Path

for _k in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
    os.environ[_k] = "1"

import numpy as np
if site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())
import cv2
cv2.setNumThreads(1)

ROOT = Path(__file__).resolve().parents[3]
for _p in (ROOT / "verification/sim_python", ROOT / "software/host_pc"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import contest_v6 as c6
import stereo_v6_golden as sv6
import metrology_v6 as mv6
import metrology_v61 as mv61


def eval_config(name: str, W: int, H: int, D: int, frac: int, use_zncc: bool,
                n_frames: int, metro_mode: str, cases: list):
    rows = []
    t0 = time.perf_counter()
    for sc in cases:
        z, idx, sd, yaw, light, dims_gt, dy_res = (
            sc["z"], sc["idx"], sc["seed"], sc["yaw"], sc["light"], sc["dims"], sc["dy"]
        )
        if n_frames <= 1:
            l, r, gt, cal = c6.generate_case(z, W, H, sd, yaw, light, dims_gt, subpix_dy=dy_res, d_cx=0.0)
        else:
            # 硬件 static_pair_accum_v6 精确语义：8 帧独立传感器噪声累加，(sum + 4) >> 3
            acc_l = None
            acc_r = None
            gt = None
            cal = None
            for k in range(n_frames):
                lk, rk, gtk, calk = c6.generate_case(z, W, H, sd + k * 7919, yaw, light, dims_gt, subpix_dy=dy_res, d_cx=0.0)
                if acc_l is None:
                    acc_l = lk.astype(np.uint16)
                    acc_r = rk.astype(np.uint16)
                    gt, cal = gtk, calk
                else:
                    acc_l += lk.astype(np.uint16)
                    acc_r += rk.astype(np.uint16)
            l = np.clip((acc_l + (n_frames // 2)) // n_frames, 0, 255).astype(np.uint8)
            r = np.clip((acc_r + (n_frames // 2)) // n_frames, 0, 255).astype(np.uint8)

        st = sv6.run_stereo_v6(l, r, dmax=D, frac=frac, strict_mask=True, strict_c63=True, use_zncc=use_zncc)
        q = st["ref_q"] if use_zncc else st["med_q"]
        conf = st["ref_conf"] if use_zncc else st["sgm_conf"]
        vm = (q > 0) & (q != 65535) & np.isfinite(gt) & (gt > 0)
        mae = float(np.mean(np.abs(q[vm].astype(np.float64) / (1 << frac) - gt[vm]))) if int(vm.sum()) > 0 else float("nan")

        try:
            if metro_mode == "v61_full":
                res = mv61.measure_box_v61(
                    l, r, q, fx=cal["fx"], fy=cal["fy"], cx=cal["cx"], cy=cal["cy"],
                    baseline_mm=cal["baseline_mm"], frac=frac, d_cx=cal["d_cx"],
                    conf_u8=conf, use_photometric=True, use_hw_filter=True, enable_gate=True,
                )
            else:
                res = mv6.measure_box_v6(
                    l, r, q, fx=cal["fx"], fy=cal["fy"], cx=cal["cx"], cy=cal["cy"],
                    baseline_mm=cal["baseline_mm"], frac=frac, d_cx=cal["d_cx"],
                    conf_u8=conf, mode=metro_mode,
                )
        except Exception as exc:
            res = {"valid": False, "reject_reason": f"exc:{type(exc).__name__}"}

        s = c6.score_prediction(res, dims_gt, z)
        sl, sw, sh, sv = s["signed_pct"]
        rows.append({
            "config": name, "z_mm": z, "light": light, "yaw": round(yaw, 2),
            "pass": int(s["pass"]), "reject": int(not res.get("valid", False)),
            "disp_mae": round(mae, 5),
            "abs_L": round(abs(sl), 3) if np.isfinite(sl) else 999.0,
            "abs_W": round(abs(sw), 3) if np.isfinite(sw) else 999.0,
            "abs_H": round(abs(sh), 3) if np.isfinite(sh) else 999.0,
            "max_err": round(max(abs(sl), abs(sw), abs(sh)), 3) if np.isfinite(sl) else 999.0,
        })

    elapsed = time.perf_counter() - t0
    by_z = {}
    for z in (500, 1000, 2000, 3000):
        sub = [r for r in rows if r["z_mm"] == z]
        p = sum(r["pass"] for r in sub)
        med_h = float(np.median([r["abs_H"] for r in sub]))
        med_m = float(np.median([r["max_err"] for r in sub]))
        by_z[z] = {"pass": p, "total": len(sub), "med_H": round(med_h, 3), "med_max": round(med_m, 3)}
    tot_p = sum(r["pass"] for r in rows)
    low_sub = [r for r in rows if r["light"] == "lowlight"]
    low_p = sum(r["pass"] for r in low_sub)
    mae_avg = float(np.nanmean([r["disp_mae"] for r in rows]))
    summary = {
        "config": name, "res": f"{W}x{H}", "D": D, "frac": frac, "zncc": int(use_zncc),
        "frames": n_frames, "metro": metro_mode,
        "pass_total": f"{tot_p}/{len(rows)}",
        "pass_500": f"{by_z[500]['pass']}/{by_z[500]['total']}",
        "pass_1000": f"{by_z[1000]['pass']}/{by_z[1000]['total']}",
        "pass_2000": f"{by_z[2000]['pass']}/{by_z[2000]['total']}",
        "pass_3000": f"{by_z[3000]['pass']}/{by_z[3000]['total']}",
        "pass_lowlight": f"{low_p}/{len(low_sub)}",
        "mae_px": round(mae_avg, 4),
        "med_H_3m_pct": by_z[3000]["med_H"],
        "med_max_3m_pct": by_z[3000]["med_max"],
        "elapsed_s": round(elapsed, 1),
    }
    print(f"[A6] {name:28s} | total={summary['pass_total']:5s} (500:{summary['pass_500']} 1k:{summary['pass_1000']} 2k:{summary['pass_2000']} 3k:{summary['pass_3000']}) low={summary['pass_lowlight']} | MAE={mae_avg:.4f}px | 3m_medH={by_z[3000]['med_H']:.2f}% ({elapsed:.1f}s)", flush=True)
    return summary, rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=555001)
    ap.add_argument("--per-dist-light", type=int, default=3, help="每(距离,光照)组合样本数，默认 3 -> 4*3*3=36 场景")
    ap.add_argument("--out-dir", default=str(ROOT / "verification/board_test_kit" / "results" / "A6_algorithm_ablation"))
    args = ap.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    rng = np.random.default_rng(args.seed)
    cases = []
    idx = 0
    for z in (500, 1000, 2000, 3000):
        for light in ("normal", "bright", "lowlight"):
            for _ in range(args.per_dist_light):
                sd = int(rng.integers(10000, 999999))
                yaw = float(rng.uniform(8.0, 78.0))
                L_b = float(rng.uniform(145.0, 225.0))
                W_b = float(rng.uniform(95.0, min(150.0, L_b - 25.0)))
                H_b = float(rng.uniform(62.0, 102.0))
                dy = float(rng.uniform(-0.15, 0.15))
                cases.append({"z": z, "idx": idx, "seed": sd, "yaw": yaw, "light": light, "dims": (L_b, W_b, H_b), "dy": dy})
                idx += 1

    print(f"=== A6 ALGORITHM ABLATION SUITE ({len(cases)} balanced 4-dist x 3-light scenes, seed={args.seed}) ===", flush=True)

    configs = [
        ("01_VGA_D64_Q4_noZNCC",      640,  480, 64, 4, False, 1, "v61_full"),
        ("02_960x540_D96_Q6_ZNCC",    960,  540, 96, 6, True,  1, "v61_full"),
        ("03_720p_D96_Q4_noZNCC",    1280,  720, 96, 4, False, 1, "v61_full"),
        ("04_720p_D96_Q6_noZNCC",    1280,  720, 96, 6, False, 1, "v61_full"),
        ("05_720p_D96_Q6_ZNCC_v5",   1280,  720, 96, 6, True,  1, "v5_baseline"),
        ("06_720p_D96_Q6_ZNCC_jH",   1280,  720, 96, 6, True,  1, "joint_H"),
        ("07_720p_D96_Q6_ZNCC_v61",  1280,  720, 96, 6, True,  1, "v61_full"),
        ("08_720p_D96_Q6_ZNCC_8F",   1280,  720, 96, 6, True,  8, "v61_full"),
    ]

    summaries = []
    all_rows = []
    for cfg in configs:
        s, r = eval_config(*cfg, cases=cases)
        summaries.append(s)
        all_rows.extend(r)

    # Save CSVs + Markdown report
    sum_csv = out_dir / "ablation_summary.csv"
    with open(sum_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(summaries[0].keys()))
        w.writeheader()
        w.writerows(summaries)

    det_csv = out_dir / "ablation_details.csv"
    with open(det_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(all_rows[0].keys()))
        w.writeheader()
        w.writerows(all_rows)

    md_lines = [
        f"# OmniStereo-PG200 v6.1 算法全维度消融实验报告 (A6)",
        f"",
        f"- 样本规模：{len(cases)} 场景（4 距离 × 3 光照均衡采样，seed={args.seed}，零真值泄漏）",
        f"- 生成时间：{time.strftime('%Y-%m-%d %H:%M:%S')}",
        f"",
        "| 配置 | 分辨率 | D | Frac | ZNCC | 帧数 | 计量器 | 总通过 | 0.5m | 1m | 2m | 3m | 弱光 | 视差 MAE | 3m 中位 H 误差 | 耗时(s) |",
        "|---|---|---:|---:|---:|---:|---|---|---|---|---|---|---|---:|---:|---:|",
    ]
    for s in summaries:
        md_lines.append(
            f"| {s['config']} | {s['res']} | {s['D']} | Q{s['frac']} | {s['zncc']} | {s['frames']} | {s['metro']} | "
            f"**{s['pass_total']}** | {s['pass_500']} | {s['pass_1000']} | {s['pass_2000']} | {s['pass_3000']} | "
            f"{s['pass_lowlight']} | {s['mae_px']:.4f} px | {s['med_H_3m_pct']:.2f}% | {s['elapsed_s']} |"
        )
    (out_dir / "ablation_report.md").write_text("\n".join(md_lines) + "\n", encoding="utf-8")
    (out_dir / "ablation_summary.json").write_text(json.dumps(summaries, indent=2), encoding="utf-8")
    print(f"\n[A6 DONE] 消融报告已保存: {out_dir / 'ablation_report.md'}", flush=True)


if __name__ == "__main__":
    main()
