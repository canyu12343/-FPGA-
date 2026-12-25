#!/usr/bin/env python3
"""
contest_v61.py — OmniStereo-PG200 v6.1 Frozen Blind Evaluation & Ablation Suite (P2.2 / P2.3)

Strict integrity protocol:
  - Explicit --mode parameter (no hardcoded mode in run_unseen_frozen!)
  - Records full SHA-256 freeze manifest of ALL golden/metrology/generator/evaluator source files
    + exact config JSON BEFORE running any unseen scene.
  - Zero GT leakage: GT enters ONLY score_prediction(), NEVER inference/fallback/parameters.
  - Reject, exception, NaN, or Inf ALWAYS counts as FAIL.
  - Saves per-scene JSONL and CSV with L/W/H/V predictions, signed errors, disparity MAE,
    reject_reason, dy_res_est, confidence, and runtime_ms.
  - Computes per-distance pass rate, Wilson 95% CI, reject rate, P50/P90/P95 max error,
    and per-dimension failure breakdown (L/W/H/V/reject).
"""
import argparse
import csv
import hashlib
import json
import math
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

ROOT = Path(__file__).resolve().parents[2]
for _p in (ROOT / "verification/sim_python", ROOT / "software/host_pc"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import contest_v6 as c6
import stereo_v6_golden as sv6
import metrology_v6 as mv6
import metrology_v61 as mv61

DIST_LIMITS = {500: 1.0, 1000: 1.5, 2000: 2.0, 3000: 3.0}
FROZEN_SOURCE_FILES = (
    "verification/sim_python/stereo_v6_golden.py",
    "verification/sim_python/honest_blind_benchmark.py",
    "verification/sim_python/contest_v6.py",
    "verification/sim_python/contest_v61.py",
    "software/host_pc/metrology_v5.py",
    "software/host_pc/metrology_v6.py",
    "software/host_pc/metrology_v61.py",
    "software/host_pc/workstation_3d.py",
)


def compute_freeze_manifest(args) -> dict:
    files_sha = {}
    for rel in FROZEN_SOURCE_FILES:
        p = ROOT / rel
        if p.exists():
            files_sha[rel] = hashlib.sha256(p.read_bytes()).hexdigest()
    return {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "suite": args.suite,
        "mode": args.mode,
        "width": args.width,
        "height": args.height,
        "dmax": args.dmax,
        "frac": args.frac,
        "unseen_count_per_dist": args.unseen_count,
        "unseen_seed": args.unseen_seed,
        "dy_range_px": [-args.dy_max, args.dy_max],
        "source_sha256": files_sha,
    }


def run_single_metrology(mode: str, l, r, q, conf, cal, frac: int):
    if mode == "v61_full":
        return mv61.measure_box_v61(
            l, r, q, fx=cal["fx"], fy=cal["fy"], cx=cal["cx"], cy=cal["cy"],
            baseline_mm=cal["baseline_mm"], frac=frac, d_cx=cal["d_cx"],
            conf_u8=conf, use_photometric=True, use_hw_filter=True, enable_gate=True,
        )
    elif mode == "v61_nophoto":
        return mv61.measure_box_v61(
            l, r, q, fx=cal["fx"], fy=cal["fy"], cx=cal["cx"], cy=cal["cy"],
            baseline_mm=cal["baseline_mm"], frac=frac, d_cx=cal["d_cx"],
            conf_u8=conf, use_photometric=False, use_hw_filter=True, enable_gate=True,
        )
    else:
        return mv6.measure_box_v6(
            l, r, q, fx=cal["fx"], fy=cal["fy"], cx=cal["cx"], cy=cal["cy"],
            baseline_mm=cal["baseline_mm"], frac=frac, d_cx=cal["d_cx"],
            conf_u8=conf, mode=mode,
        )


def run_frozen_suite(args):
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    tag = args.tag or f"{args.suite}_{args.mode}_seed{args.unseen_seed}"

    manifest = compute_freeze_manifest(args)
    manifest_path = out_dir / f"{tag}_freeze_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    jsonl_path = out_dir / f"{tag}_scenes.jsonl"
    csv_path = out_dir / f"{tag}_scenes.csv"
    summary_path = out_dir / f"{tag}_summary.json"

    print(
        f"=== CONTEST_V61 FROZEN BLIND RUN: tag={tag} mode={args.mode} "
        f"seed={args.unseen_seed} n={args.unseen_count}/dist dy=±{args.dy_max} ===",
        flush=True,
    )
    print(f"Manifest saved: {manifest_path}", flush=True)

    rng = np.random.default_rng(args.unseen_seed)
    lights = ("normal", "bright", "lowlight")
    all_ok = True
    summary_dists = {}
    t_all = time.time()

    csv_fields = [
        "dist_mm", "idx", "seed", "light", "yaw_deg", "dy_true", "d_cx",
        "gt_L", "gt_W", "gt_H", "pred_L", "pred_W", "pred_H", "pred_V",
        "err_L_pct", "err_W_pct", "err_H_pct", "err_V_pct", "max_abs_pct",
        "disp_mae_px", "valid_rate", "dy_est", "top_photo_ok", "top_photo_cc",
        "pass", "reject", "reason", "stereo_ms", "metro_ms",
    ]

    with open(jsonl_path, "w", encoding="utf-8") as fj, open(csv_path, "w", newline="", encoding="utf-8") as fc:
        writer = csv.DictWriter(fc, fieldnames=csv_fields)
        writer.writeheader()

        for z in (500, 1000, 2000, 3000):
            records = []
            for idx in range(args.unseen_count):
                sd = int(rng.integers(10000, 999999))
                yaw = float(rng.uniform(5.0, 80.0))
                light = lights[int(rng.integers(0, 3))]
                L_b = float(rng.uniform(140.0, 230.0))
                W_b = float(rng.uniform(95.0, min(155.0, L_b - 25.0)))
                H_b = float(rng.uniform(60.0, 105.0))
                dy_res = float(rng.uniform(-args.dy_max, args.dy_max))
                dcx = float(rng.uniform(-args.dcx_max, args.dcx_max)) if args.dcx_max > 0 else 0.0

                l, r, gt, cal = c6.generate_case(
                    z, args.width, args.height, sd, yaw, light, (L_b, W_b, H_b),
                    subpix_dy=dy_res, d_cx=dcx,
                )

                t0 = time.perf_counter()
                st = sv6.run_stereo_v6(
                    l, r, dmax=args.dmax, frac=args.frac,
                    strict_mask=True, strict_c63=True, use_zncc=(args.frac == 6),
                )
                stereo_ms = (time.perf_counter() - t0) * 1000.0

                q = st["ref_q"]
                vm = (q > 0) & (q != 65535) & np.isfinite(gt) & (gt > 0)
                valid_rate = float(np.mean((q > 0) & (q != 65535)))
                disp_mae = float(np.mean(np.abs((q[vm].astype(np.float64) / (1 << args.frac) - dcx) - gt[vm]))) if int(vm.sum()) > 0 else float("nan")

                t1 = time.perf_counter()
                try:
                    res = run_single_metrology(args.mode, l, r, q, st["ref_conf"], cal, args.frac)
                except Exception as exc:
                    res = {"valid": False, "reject_reason": f"exception:{type(exc).__name__}"}
                metro_ms = (time.perf_counter() - t1) * 1000.0

                sc = c6.score_prediction(res, (L_b, W_b, H_b), z)
                sl, sw, sh, sv = sc["signed_pct"]
                rec = {
                    "dist_mm": z, "idx": idx, "seed": sd, "light": light,
                    "yaw_deg": round(yaw, 3), "dy_true": round(dy_res, 4), "d_cx": round(dcx, 4),
                    "gt_L": round(L_b, 3), "gt_W": round(W_b, 3), "gt_H": round(H_b, 3),
                    "pred_L": round(float(res.get("L_mm", float("nan"))), 3) if res.get("valid") else float("nan"),
                    "pred_W": round(float(res.get("W_mm", float("nan"))), 3) if res.get("valid") else float("nan"),
                    "pred_H": round(float(res.get("H_mm", float("nan"))), 3) if res.get("valid") else float("nan"),
                    "pred_V": round(float(res.get("volume_mm3", float("nan"))), 1) if res.get("valid") else float("nan"),
                    "err_L_pct": round(float(sl), 4) if np.isfinite(sl) else float("nan"),
                    "err_W_pct": round(float(sw), 4) if np.isfinite(sw) else float("nan"),
                    "err_H_pct": round(float(sh), 4) if np.isfinite(sh) else float("nan"),
                    "err_V_pct": round(float(sv), 4) if np.isfinite(sv) else float("nan"),
                    "max_abs_pct": round(float(sc["max_abs"]), 4) if np.isfinite(sc["max_abs"]) else float("nan"),
                    "disp_mae_px": round(disp_mae, 5) if np.isfinite(disp_mae) else float("nan"),
                    "valid_rate": round(valid_rate, 5),
                    "dy_est": round(float(res.get("dy_res_est", 0.0)), 4) if res.get("valid") else float("nan"),
                    "top_photo_ok": int(bool(res.get("top_photo_ok", False))),
                    "top_photo_cc": round(float(res.get("top_photo_cc", 0.0)), 4),
                    "pass": int(sc["pass"]),
                    "reject": int(sc["reject"]),
                    "reason": sc["reason"],
                    "stereo_ms": round(stereo_ms, 2),
                    "metro_ms": round(metro_ms, 2),
                }
                records.append(rec)
                fj.write(json.dumps(rec) + "\n")
                writer.writerow(rec)
                if (idx + 1) % 25 == 0:
                    kp_so_far = sum(r["pass"] for r in records)
                    print(f"  [z={z:4d}] progress {idx+1:3d}/{args.unseen_count} pass={kp_so_far}/{idx+1} ({time.time()-t_all:.1f}s)", flush=True)

            n = len(records)
            kp = sum(r["pass"] for r in records)
            kr = sum(r["reject"] for r in records)
            lo, hi = c6.wilson_ci_95(kp, n)
            rate = 100.0 * kp / max(n, 1)
            lim = DIST_LIMITS[z]

            # Unconditional max_abs (treat rejects/NaNs as +inf for honest percentiles!)
            max_e = np.array([r["max_abs_pct"] if np.isfinite(r["max_abs_pct"]) else 999.0 for r in records])
            p50, p90, p95 = [float(np.percentile(max_e, q)) for q in (50, 90, 95)]
            maes = [r["disp_mae_px"] for r in records if np.isfinite(r["disp_mae_px"])]
            med_mae = float(np.median(maes)) if maes else float("nan")

            f_L = sum(1 for r in records if (r["reject"] == 0 and abs(r["err_L_pct"]) >= lim))
            f_W = sum(1 for r in records if (r["reject"] == 0 and abs(r["err_W_pct"]) >= lim))
            f_H = sum(1 for r in records if (r["reject"] == 0 and abs(r["err_H_pct"]) >= lim))
            f_V = sum(1 for r in records if (r["reject"] == 0 and abs(r["err_V_pct"]) >= lim))

            summary_dists[str(z)] = {
                "n": n, "pass": kp, "rate_pct": round(rate, 2),
                "wilson_ci95": [round(lo, 2), round(hi, 2)],
                "reject": kr, "med_mae_px": round(med_mae, 5),
                "p50_max_err_pct": round(p50, 3), "p90_max_err_pct": round(p90, 3), "p95_max_err_pct": round(p95, 3),
                "fail_counts": {"L": f_L, "W": f_W, "H": f_H, "V": f_V, "reject": kr},
            }
            print(
                f"UNSEEN_DIST z={z:4d}: pass={kp:3d}/{n} ({rate:5.2f}%, CI95=[{lo:4.1f}%,{hi:4.1f}%]) "
                f"rej={kr} MAE={med_mae:.4f}px P50={p50:.2f}% P90={p90:.2f}% P95={p95:.2f}% "
                f"fail(L/W/H/V)={f_L}/{f_W}/{f_H}/{f_V}",
                flush=True,
            )
            if rate < 95.0:
                all_ok = False

    out_sum = {
        "manifest": manifest,
        "elapsed_s": round(time.time() - t_all, 1),
        "all_dist_ge_95pct": bool(all_ok),
        "distances": summary_dists,
        "jsonl": str(jsonl_path),
        "csv": str(csv_path),
    }
    summary_path.write_text(json.dumps(out_sum, indent=2), encoding="utf-8")
    print(f"\nSUMMARY tag={tag}: all_dist_ge_95pct={int(all_ok)} elapsed={time.time()-t_all:.1f}s summary={summary_path}", flush=True)
    return 0 if all_ok else 1


def main():
    p = argparse.ArgumentParser(description="OmniStereo-PG200 v6.1 Frozen Blind Evaluation Suite")
    p.add_argument("--suite", choices=("unseen_frozen", "dev_diag"), default="unseen_frozen")
    p.add_argument("--mode", type=str, default="v61_full")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--dmax", type=int, default=96)
    p.add_argument("--frac", type=int, default=6)
    p.add_argument("--unseen-count", type=int, default=100)
    p.add_argument("--unseen-seed", type=int, default=20261217)
    p.add_argument("--dy-max", type=float, default=0.15)
    p.add_argument("--dcx-max", type=float, default=0.0)
    p.add_argument("--out-dir", type=str, default="D:/FPGA/.sim_out/v61/blind")
    p.add_argument("--tag", type=str, default="")
    args = p.parse_args()
    sys.exit(run_frozen_suite(args))


if __name__ == "__main__":
    main()
