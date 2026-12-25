#!/usr/bin/env python3
"""
contest_v5.py — OmniStereo-PG200 v5 独立开发集 / 留出集 / 100 样本未见集评测入口

严格红线:
  - 零 GT 泄漏: 仅将标定相机参数 + 双目图像 + 估计视差送入 metrology_v5
  - 拒测、NaN、异常结果一律计 FAIL
  - 支持 --suite development (场景 A), holdout (场景 B-E, 16 组), unseen (每距离 >=100 独立随机样本)
"""
import argparse
import os
import sys
import site
import time
from pathlib import Path

for _k in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
    os.environ[_k] = "1"

import numpy as np
if site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())
import cv2
cv2.setNumThreads(1)

ROOT = Path(__file__).resolve().parents[2]
for _p in (ROOT / "verification/sim_python", ROOT / "software/host_pc"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import honest_blind_benchmark as hbb
import stereo_v5_golden as sv5
import metrology_v5 as mv5

DIST_LIMITS = {500: 1.0, 1000: 1.5, 2000: 2.0, 3000: 3.0}
DEV_MAE_LIMITS = {500: 0.190, 1000: 0.061, 2000: 0.034, 3000: 0.035}
DEV_COV_LIMITS = {500: 93.0,  1000: 96.0,  2000: 97.0,  3000: 98.0}

DEV_CASES = [
    ("A", 2026, 28.0, "normal", (180.0, 120.0, 80.0)),
]

HOLDOUT_CASES = [
    ("B", 9301, 12.0, "normal",   (180.0, 120.0, 80.0)),
    ("C", 3215, 42.0, "normal",   (210.0, 135.0, 90.0)),
    ("D", 8507, 67.0, "bright",   (160.0, 105.0, 70.0)),
    ("E", 4227, 25.0, "lowlight", (180.0, 120.0, 80.0)),
]


def _render_pair(z_mm, W, H, fx, B, seed, yaw_deg, light, box_lwh, subpix_dy=0.0):
    l, r, gt, *_ = hbb.render_blind_pair(
        z_mm, box_lwh, yaw_deg, light, fx, B, W, H, int(seed)
    )
    if abs(subpix_dy) > 1e-6:
        M = np.float32([[1.0, 0.0, 0.0], [0.0, 1.0, float(subpix_dy)]])
        r = cv2.warpAffine(r, M, (W, H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    return l, r, gt


def eval_single(tag, z_mm, W, H, dmax, frac, seed, yaw_deg, light, box_lwh, enable_zncc=True, subpix_dy=0.0):
    fx = 586.0 * W / 640.0
    B = 30.0
    l, r, gt = _render_pair(z_mm, W, H, fx, B, seed, yaw_deg, light, box_lwh, subpix_dy=subpix_dy)
    out = sv5.run_stereo_v5_golden(l, r, dmax=dmax, frac=frac, enable_zncc=enable_zncc)
    q = out["refined"]
    ok = (q > 0) & (q != 65535)
    raw_ok = (out["raw"] > 0) & (out["raw"] != 65535)
    scale = float(1 << frac)
    diff = np.abs(q[ok].astype(np.float64) / scale - gt[ok])
    mae = float(diff.mean()) if diff.size else float("nan")
    bad1 = float(100.0 * (diff > 1.0).mean()) if diff.size else 100.0
    cov = float(100.0 * ok.mean())
    raw_cov = float(100.0 * raw_ok.mean())

    m = mv5.measure_box_v5(l, r, q, fx=fx, fy=fx, cx=W * 0.5, cy=H * 0.5, baseline_mm=B, frac=frac)
    gt_vec = np.array([box_lwh[0], box_lwh[1], box_lwh[2], box_lwh[0] * box_lwh[1] * box_lwh[2]], dtype=np.float64)
    lim = DIST_LIMITS[z_mm]
    if not m["valid"]:
        err = np.full(4, np.nan)
        passed = 0
        reason = m["reject_reason"]
    else:
        pred = np.array([m["L_mm"], m["W_mm"], m["H_mm"], m["volume_mm3"]], dtype=np.float64)
        err = np.abs(pred / gt_vec - 1.0) * 100.0
        passed = int(np.all(np.isfinite(err)) and np.all(err < lim))
        reason = "OK" if passed else "ERR_LIMIT"

    return {
        "tag": tag, "z": z_mm, "seed": seed, "yaw": yaw_deg, "light": light,
        "mae": mae, "cov": cov, "raw_cov": raw_cov, "bad1": bad1,
        "L": float(err[0]), "W": float(err[1]), "H": float(err[2]), "V": float(err[3]),
        "max_err": float(np.nanmax(err)) if np.all(np.isfinite(err)) else float("nan"),
        "pass": passed, "reason": reason,
    }


def run_suite(args):
    W, H, D, F = args.width, args.height, args.dmax, args.frac
    en_zncc = (not args.no_zncc) and (F == 6)
    print(f"suite={args.suite},W={W},H={H},D={D},F={F},zncc={int(en_zncc)},numba={int(sv5.HAS_NUMBA)}", flush=True)
    print("tag,z,mae,cov,raw_cov,bad1,L,W,H,V,pass,reason", flush=True)

    rows = []
    if args.suite == "development":
        for tag, seed, yaw, light, box in DEV_CASES:
            for z in (500, 1000, 2000, 3000):
                row = eval_single(tag, z, W, H, D, F, seed, yaw, light, box, enable_zncc=en_zncc)
                rows.append(row)
                print(
                    f"{row['tag']},{row['z']},{row['mae']:.6f},{row['cov']:.3f},{row['raw_cov']:.3f},"
                    f"{row['bad1']:.4f},{row['L']:.4f},{row['W']:.4f},{row['H']:.4f},{row['V']:.4f},"
                    f"{row['pass']},{row['reason']}",
                    flush=True,
                )
        n_pass = sum(r["pass"] for r in rows)
        mae_ok = all(r["mae"] <= DEV_MAE_LIMITS[r["z"]] for r in rows)
        cov_ok = all(r["cov"] >= DEV_COV_LIMITS[r["z"]] for r in rows)
        print(f"SUMMARY development: pass={n_pass}/{len(rows)} mae_gate={int(mae_ok)} cov_gate={int(cov_ok)}", flush=True)
        return 0 if (n_pass == len(rows) and mae_ok and cov_ok) else 1

    elif args.suite == "holdout":
        for tag, seed, yaw, light, box in HOLDOUT_CASES:
            for z in (500, 1000, 2000, 3000):
                row = eval_single(tag, z, W, H, D, F, seed, yaw, light, box, enable_zncc=en_zncc)
                rows.append(row)
                print(
                    f"{row['tag']},{row['z']},{row['mae']:.6f},{row['cov']:.3f},{row['raw_cov']:.3f},"
                    f"{row['bad1']:.4f},{row['L']:.4f},{row['W']:.4f},{row['H']:.4f},{row['V']:.4f},"
                    f"{row['pass']},{row['reason']}",
                    flush=True,
                )
        n_pass = sum(r["pass"] for r in rows)
        print(f"SUMMARY holdout: pass={n_pass}/{len(rows)}", flush=True)
        return 0 if n_pass == len(rows) else 1

    elif args.suite == "unseen":
        rng = np.random.default_rng(args.unseen_seed)
        lights = ("normal", "bright", "lowlight")
        n_per = args.unseen_count
        all_ok = True
        for z in (500, 1000, 2000, 3000):
            z_rows = []
            for idx in range(n_per):
                sd = int(rng.integers(10000, 999999))
                yaw = float(rng.uniform(5.0, 80.0))
                light = lights[int(rng.integers(0, 3))]
                L_b = float(rng.uniform(140.0, 230.0))
                W_b = float(rng.uniform(95.0, min(155.0, L_b - 25.0)))
                H_b = float(rng.uniform(60.0, 105.0))
                dy_res = float(rng.uniform(-0.15, 0.15))
                row = eval_single(f"U{z}_{idx:03d}", z, W, H, D, F, sd, yaw, light, (L_b, W_b, H_b),
                                  enable_zncc=en_zncc, subpix_dy=dy_res)
                z_rows.append(row)
                if idx < 5 or not row["pass"]:
                    print(
                        f"{row['tag']},{row['z']},{row['mae']:.6f},{row['cov']:.3f},{row['raw_cov']:.3f},"
                        f"{row['bad1']:.4f},{row['L']:.4f},{row['W']:.4f},{row['H']:.4f},{row['V']:.4f},"
                        f"{row['pass']},{row['reason']}",
                        flush=True,
                    )
            rate = 100.0 * sum(r["pass"] for r in z_rows) / max(len(z_rows), 1)
            maes = [r["mae"] for r in z_rows if np.isfinite(r["mae"])]
            max_es = [r["max_err"] for r in z_rows if np.isfinite(r["max_err"])]
            print(
                f"UNSEEN_DIST z={z} n={len(z_rows)} pass_rate={rate:.2f}% "
                f"mae_med={np.median(maes):.5f} err_p95={np.percentile(max_es, 95):.3f}%",
                flush=True,
            )
            if rate < 95.0:
                all_ok = False
        print(f"SUMMARY unseen: all_dist_ge_95pct={int(all_ok)}", flush=True)
        return 0 if all_ok else 1

    return 2


def main():
    p = argparse.ArgumentParser(description="OmniStereo-PG200 v5 Contest Benchmark")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--dmax", type=int, default=96)
    p.add_argument("--frac", type=int, default=6)
    p.add_argument("--suite", choices=("development", "holdout", "unseen"), default="development")
    p.add_argument("--no-zncc", action="store_true")
    p.add_argument("--unseen-count", type=int, default=100)
    p.add_argument("--unseen-seed", type=int, default=20261216)
    args = p.parse_args()
    sys.exit(run_suite(args))


if __name__ == "__main__":
    main()
