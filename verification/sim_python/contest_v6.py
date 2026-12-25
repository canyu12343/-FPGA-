#!/usr/bin/env python3
"""
contest_v6.py — OmniStereo-PG200 v6 Layered Metrology Benchmark & 6-Column Ablation

Strict integrity rules:
  - Layered architecture: generate_case() -> run_stereo_and_metrology() -> score_results()
  - Zero GT leakage: evaluator receives ONLY (left, right, calib_params, disp_q, conf_u8)
  - Reject, NaN, Inf, or exception ALWAYS counts as FAIL
  - Computes Wilson 95% confidence interval for pass rate at each distance
  - Suites:
      * dev_mini      : NEW small 16-scene dev mini-set (4/distance across 0.5/1/2/3m, diverse yaw/light/d_cx)
      * ablation_mini : 6-column ablation (v5_baseline, canon_only, joint_H, joint_outline, v6_no_hw, v6_full)
      * analytic_check: Independent analytical projection & parallel-plane d_eff unit verification
      * unseen_frozen : Frozen 400-scene (100/distance) blind evaluation entry (PREPARED, do NOT run in short sprint!)
"""
import argparse
import hashlib
import math
import os
import sys
import site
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
import stereo_v6_golden as sv6
import metrology_v6 as mv6

DIST_LIMITS = {500: 1.0, 1000: 1.5, 2000: 2.0, 3000: 3.0}
ABLATION_MODES = ("v5_baseline", "canon_only", "joint_H", "joint_outline", "v6_no_hw", "v6_full")

# Brand-new small development mini-set (distinct seeds from holdout B-E and unseen 20261216!)
DEV_MINI_SPECS = [
    # (tag, seed, yaw, light, box_lwh, subpix_dy, d_cx_px)
    ("M1", 71011, 18.0, "normal",   (185.0, 125.0, 82.0),  0.00, 0.0),
    ("M2", 72022, 54.0, "bright",   (165.0, 110.0, 72.0),  0.10, 0.0),
    ("M3", 73033, 33.0, "lowlight", (200.0, 130.0, 88.0), -0.10, 0.0),
    ("M4", 74044, 71.0, "normal",   (150.0, 100.0, 65.0),  0.12, 0.0),
]


def wilson_ci_95(k: int, n: int):
    if n <= 0:
        return 0.0, 0.0
    z = 1.959963984540054
    p = k / n
    den = 1.0 + z * z / n
    cen = (p + z * z / (2.0 * n)) / den
    rad = (z * math.sqrt((p * (1.0 - p) + z * z / (4.0 * n)) / n)) / den
    return 100.0 * max(0.0, cen - rad), 100.0 * min(1.0, cen + rad)


def generate_case(z_mm: int, W: int, H: int, seed: int, yaw_deg: float, light: str,
                  box_lwh: tuple, subpix_dy: float = 0.0, d_cx: float = 0.0):
    fx = 586.0 * W / 640.0
    B = 30.0
    l, r, gt, *_ = hbb.render_blind_pair(z_mm, box_lwh, yaw_deg, light, fx, B, W, H, int(seed))
    if abs(subpix_dy) > 1e-6 or abs(d_cx) > 1e-6:
        # Shift right image by (-d_cx, subpix_dy) -> effective disparity shifts by +d_cx
        M = np.float32([[1.0, 0.0, float(-d_cx)], [0.0, 1.0, float(subpix_dy)]])
        r = cv2.warpAffine(r, M, (W, H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    calib = dict(fx=fx, fy=fx, cx=W * 0.5, cy=H * 0.5, baseline_mm=B, d_cx=d_cx)
    return l, r, gt, calib


def score_prediction(m: dict, box_lwh: tuple, z_mm: int):
    gt = np.array([box_lwh[0], box_lwh[1], box_lwh[2], box_lwh[0] * box_lwh[1] * box_lwh[2]], dtype=np.float64)
    lim = DIST_LIMITS[z_mm]
    if not m.get("valid", False):
        return {
            "pass": 0, "reject": 1, "reason": m.get("reject_reason", "rejected"),
            "signed_pct": np.full(4, np.nan), "abs_pct": np.full(4, np.nan), "max_abs": float("nan"),
        }
    pred = np.array([m["L_mm"], m["W_mm"], m["H_mm"], m["volume_mm3"]], dtype=np.float64)
    if not np.all(np.isfinite(pred)):
        return {
            "pass": 0, "reject": 1, "reason": "non_finite",
            "signed_pct": np.full(4, np.nan), "abs_pct": np.full(4, np.nan), "max_abs": float("nan"),
        }
    signed = (pred / gt - 1.0) * 100.0
    abs_e = np.abs(signed)
    passed = int(np.all(abs_e < lim))
    return {
        "pass": passed, "reject": 0, "reason": "OK" if passed else "ERR_LIMIT",
        "signed_pct": signed, "abs_pct": abs_e, "max_abs": float(np.max(abs_e)),
    }


def run_analytic_check():
    """Independent analytical check of unified d_cx canonicalization + parallel-plane Huber-IRLS H recovery."""
    W, H = 640, 360
    fx = 586.0 * W / 640.0
    fy = fx
    cx, cy = W * 0.5, H * 0.5
    B = 30.0
    d_cx = 1.75
    fb = fx * B

    # Analytical tilted desk: n = [0.04, 0.42, -0.9066], b = 2720 mm (Z ≈ 3000 mm)
    n_true = np.array([0.04, 0.42, -math.sqrt(1.0 - 0.04**2 - 0.42**2)], dtype=np.float64)
    b_true = 2720.0
    H_true = 80.0

    yy, xx = np.indices((H, W))
    rx = (xx - cx) / fx
    ry = (yy - cy) / fy
    rays = np.stack((rx, ry, np.ones_like(rx, dtype=np.float64)), axis=2)
    nz = rays @ n_true

    box_mask = (xx >= 240) & (xx <= 400) & (yy >= 120) & (yy <= 240)
    z_desk = -b_true / nz
    z_top = (H_true - b_true) / nz
    z_gt = np.where(box_mask, z_top, z_desk)
    rng = np.random.default_rng(42)
    d_true = fb / z_gt + d_cx + rng.normal(0.0, 0.03, size=(H, W))
    disp_q = np.clip(np.rint(d_true * 64.0), 1, 65534).astype(np.uint16)
    # Inject 5% invalid holes to verify normalized Gaussian ignores invalid pixels!
    holes = rng.random((H, W)) < 0.05
    disp_q[holes] = 65535

    d_eff, valid, raw_m, w = mv6.canonicalize_pair(disp_q, frac=6, d_cx=d_cx)
    pl = mv6.fit_parallel_planes(d_eff, valid, raw_m, w, fx, fy, cx, cy, B, enable_joint_H=True)
    assert pl["valid"], f"Analytic plane fit failed: {pl}"
    h_err_pct = abs(pl["height"] - H_true) / H_true * 100.0
    ang_deg = math.degrees(math.acos(np.clip(abs(float(np.dot(pl["n"], n_true))), 0.0, 1.0)))
    print(
        f"[ANALYTIC_CHECK] d_cx={d_cx:.2f}px H_true={H_true:.1f}mm H_est={pl['height']:.3f}mm "
        f"(err={h_err_pct:.3f}%) sigma_H={pl['sigma_H']:.3f}mm normal_err={ang_deg:.4f}deg",
        flush=True,
    )
    assert h_err_pct < 0.5 and ang_deg < 0.2, f"Analytic accuracy check failed: h_err={h_err_pct}%, ang={ang_deg}deg"
    print("PASS: contest_v6 analytic_check PASSED!", flush=True)
    return 0


def run_dev_mini(W: int, H: int, D: int, F: int, do_ablation: bool = False):
    modes = ABLATION_MODES if do_ablation else ("v5_baseline", "v6_full")
    print(f"suite={'ablation_mini' if do_ablation else 'dev_mini'},W={W},H={H},D={D},F={F},modes={','.join(modes)}", flush=True)
    stats = {m: {z: [] for z in (500, 1000, 2000, 3000)} for m in modes}

    for tag, seed, yaw, light, box, dy, dcx in DEV_MINI_SPECS:
        for z in (500, 1000, 2000, 3000):
            l, r, gt, cal = generate_case(z, W, H, seed, yaw, light, box, subpix_dy=dy, d_cx=dcx)
            st = sv6.run_stereo_v6(l, r, dmax=D, frac=F, strict_mask=True, strict_c63=True, use_zncc=(F == 6))
            q = st["ref_q"]
            conf = st["ref_conf"]
            for m_name in modes:
                try:
                    res = mv6.measure_box_v6(
                        l, r, q, fx=cal["fx"], fy=cal["fy"], cx=cal["cx"], cy=cal["cy"],
                        baseline_mm=cal["baseline_mm"], frac=F, d_cx=cal["d_cx"],
                        conf_u8=conf, mode=m_name,
                    )
                except Exception as exc:
                    res = {"valid": False, "reject_reason": f"exception:{type(exc).__name__}"}
                sc = score_prediction(res, box, z)
                stats[m_name][z].append(sc)
                if m_name in ("v5_baseline", "v6_full"):
                    s_l, s_w, s_h, s_v = sc["signed_pct"]
                    print(
                        f"  {m_name:13s} {tag} z={z:4d} {light:8s} yaw={yaw:4.1f} | "
                        f"L={s_l:+6.2f}% W={s_w:+6.2f}% H={s_h:+6.2f}% V={s_v:+6.2f}% | "
                        f"pass={sc['pass']} ({sc['reason']})",
                        flush=True,
                    )

    print("\n=== SUMMARY BY MODE & DISTANCE (DEV MINI-SET, NOT 400-SCENE UNSEEN!) ===", flush=True)
    for m_name in modes:
        parts = []
        tot_p, tot_n, tot_r = 0, 0, 0
        for z in (500, 1000, 2000, 3000):
            arr = stats[m_name][z]
            kp = sum(x["pass"] for x in arr)
            kr = sum(x["reject"] for x in arr)
            nn = len(arr)
            tot_p += kp; tot_n += nn; tot_r += kr
            lo, hi = wilson_ci_95(kp, nn)
            h_errs = [abs(x["signed_pct"][2]) for x in arr if np.isfinite(x["signed_pct"][2])]
            h_max = max(h_errs) if h_errs else float("nan")
            parts.append(f"{z}mm:{kp}/{nn}(CI[{lo:.0f},{hi:.0f}]%,maxH={h_max:.2f}%)")
        print(f"  {m_name:13s} | total={tot_p:2d}/{tot_n:2d} rej={tot_r} | " + "  ".join(parts), flush=True)
    return 0


def run_unseen_frozen(args):
    """Frozen 400-scene blind evaluation entry (records SHA-256 of stereo_v6_golden + metrology_v6)."""
    sha = {}
    for rel in ("verification/sim_python/stereo_v6_golden.py", "software/host_pc/metrology_v6.py"):
        sha[rel] = hashlib.sha256((ROOT / rel).read_bytes()).hexdigest()[:16]
    print(f"UNSEEN_FROZEN sha={sha} seed={args.unseen_seed} n_per_dist={args.unseen_count}", flush=True)
    rng = np.random.default_rng(args.unseen_seed)
    lights = ("normal", "bright", "lowlight")
    all_ok = True
    for z in (500, 1000, 2000, 3000):
        arr = []
        for idx in range(args.unseen_count):
            sd = int(rng.integers(10000, 999999))
            yaw = float(rng.uniform(5.0, 80.0))
            light = lights[int(rng.integers(0, 3))]
            L_b = float(rng.uniform(140.0, 230.0))
            W_b = float(rng.uniform(95.0, min(155.0, L_b - 25.0)))
            H_b = float(rng.uniform(60.0, 105.0))
            dy_res = float(rng.uniform(-0.15, 0.15))
            l, r, gt, cal = generate_case(z, args.width, args.height, sd, yaw, light, (L_b, W_b, H_b), subpix_dy=dy_res)
            st = sv6.run_stereo_v6(l, r, dmax=args.dmax, frac=args.frac, strict_mask=True, strict_c63=True, use_zncc=(args.frac == 6))
            try:
                res = mv6.measure_box_v6(
                    l, r, st["ref_q"], fx=cal["fx"], fy=cal["fy"], cx=cal["cx"], cy=cal["cy"],
                    baseline_mm=cal["baseline_mm"], frac=args.frac, d_cx=cal["d_cx"],
                    conf_u8=st["ref_conf"], mode="v6_full",
                )
            except Exception as exc:
                res = {"valid": False, "reject_reason": f"exception:{type(exc).__name__}"}
            arr.append(score_prediction(res, (L_b, W_b, H_b), z))
        kp = sum(x["pass"] for x in arr)
        kr = sum(x["reject"] for x in arr)
        lo, hi = wilson_ci_95(kp, len(arr))
        rate = 100.0 * kp / max(len(arr), 1)
        print(f"UNSEEN_DIST z={z} pass={kp}/{len(arr)} ({rate:.2f}%, 95%CI=[{lo:.1f}%,{hi:.1f}%]) rej={kr}", flush=True)
        if rate < 95.0:
            all_ok = False
    print(f"SUMMARY unseen_frozen: all_dist_ge_95pct={int(all_ok)}", flush=True)
    return 0 if all_ok else 1


def main():
    p = argparse.ArgumentParser(description="OmniStereo-PG200 v6 Layered Metrology Benchmark")
    p.add_argument("--suite", choices=("analytic_check", "dev_mini", "ablation_mini", "unseen_frozen"), default="analytic_check")
    p.add_argument("--width", type=int, default=1280)
    p.add_argument("--height", type=int, default=720)
    p.add_argument("--dmax", type=int, default=96)
    p.add_argument("--frac", type=int, default=6)
    p.add_argument("--unseen-count", type=int, default=100)
    p.add_argument("--unseen-seed", type=int, default=20261217)
    args = p.parse_args()
    if args.suite == "analytic_check":
        sys.exit(run_analytic_check())
    elif args.suite == "dev_mini":
        sys.exit(run_dev_mini(args.width, args.height, args.dmax, args.frac, do_ablation=False))
    elif args.suite == "ablation_mini":
        sys.exit(run_dev_mini(args.width, args.height, args.dmax, args.frac, do_ablation=True))
    else:
        sys.exit(run_unseen_frozen(args))


if __name__ == "__main__":
    main()
