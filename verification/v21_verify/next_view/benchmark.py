"""Fixed synthetic development benchmark comparing Fixed-Angle, Visibility Baseline, and V21.

Run from repository root:
    python -B -X utf8 verification/v21_verify/next_view/benchmark.py
    python -B -X utf8 verification/v21_verify/next_view/benchmark.py --profile long

Default profile (`short`):
  - VGA:  B=30.185 mm, fx=fy=613.25, cx=320, cy=240, d_cx=0, 640x480
  - 720p: B=30.185 mm, fx=fy=1060.0, cx=640, cy=360, d_cx=0, 1280x720 (analysis only, not HD calibration)
Explicit `--profile long` keeps the original B=90/100 mm reference cameras.

Strictly single-process, single-thread (set before importing numpy), deterministic seeds,
and isolated posterior evaluation with measurement-only View-0 initialization.
"""

from __future__ import annotations

import os

# MUST set math-library single-thread limits BEFORE importing numpy
for _env_key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ[_env_key] = "1"

import argparse
from pathlib import Path
import sys
import time
import numpy as np

_VERIFY_DIR = Path(__file__).resolve().parent
if str(_VERIFY_DIR) not in sys.path:
    sys.path.insert(0, str(_VERIFY_DIR))

from evaluator import SyntheticScene, evaluate_scene_across_policies, get_peak_rss_mib  # noqa: E402


CAM_VGA_SHORT = {
    "fx": 613.25,
    "fy": 613.25,
    "cx": 320.0,
    "cy": 240.0,
    "baseline_mm": 30.185,
    "d_cx": 0.0,
    "width": 640,
    "height": 480,
}

# Analysis-only synthetic 720p short-baseline camera (NOT real HD calibration)
CAM_HD_SHORT = {
    "fx": 1060.0,
    "fy": 1060.0,
    "cx": 640.0,
    "cy": 360.0,
    "baseline_mm": 30.185,
    "d_cx": 0.0,
    "width": 1280,
    "height": 720,
}

CAM_VGA_LONG = {
    "fx": 620.0,
    "fy": 620.0,
    "cx": 320.0,
    "cy": 240.0,
    "baseline_mm": 90.0,
    "d_cx": 0.0,
    "width": 640,
    "height": 480,
}

CAM_HD_LONG = {
    "fx": 1050.0,
    "fy": 1050.0,
    "cx": 640.0,
    "cy": 360.0,
    "baseline_mm": 100.0,
    "d_cx": 0.0,
    "width": 1280,
    "height": 720,
}


def build_benchmark_scenes(profile: str = "short") -> list[SyntheticScene]:
    if profile == "short":
        cam_vga, cam_hd = CAM_VGA_SHORT, CAM_HD_SHORT
        # Near-border & near-D96 cropping distances adapted to B=30.185mm (d=94px @ Z~197mm)
        crop_left_bc = (-285.0, 95.0, 900.0)
        crop_left_yaw = -25.0
        near_dmax_dims = (180.0, 75.0, 110.0)
        near_dmax_bc = (5.0, 42.0, 325.0)
        unrec_dims = (240.0, 110.0, 140.0)
        unrec_bc = (0.0, 35.0, 265.0)
    elif profile == "long":
        cam_vga, cam_hd = CAM_VGA_LONG, CAM_HD_LONG
        crop_left_bc = (-215.0, 95.0, 960.0)
        crop_left_yaw = -15.0
        near_dmax_dims = (280.0, 105.0, 150.0)
        near_dmax_bc = (10.0, 75.0, 745.0)
        unrec_dims = (260.0, 120.0, 150.0)
        unrec_bc = (0.0, 50.0, 550.0)
    else:
        raise ValueError(f"Unknown profile: {profile}")

    return [
        # --- 1. Standard near/mid-range boxes ---
        SyntheticScene(
            name="std_vga_headon",
            category="standard",
            description="VGA 1.05m 近正对宽面 (260x95x160mm, yaw=5°)",
            camera=cam_vga,
            true_dims_mm=(260.0, 95.0, 160.0),
            true_bottom_center_mm=(0.0, 115.0, 1050.0),
            pitch_deg=18.0,
            initial_yaw_deg=5.0,
        ),
        SyntheticScene(
            name="std_hd_mid",
            category="standard",
            description="720p(分析用) 1.35m 斜放初态 (300x110x180mm, yaw=14°)",
            camera=cam_hd,
            true_dims_mm=(300.0, 110.0, 180.0),
            true_bottom_center_mm=(20.0, 130.0, 1350.0),
            pitch_deg=20.0,
            initial_yaw_deg=14.0,
        ),
        # --- 2. Cropping / tight border & disparity ---
        SyntheticScene(
            name="crop_left_border",
            category="cropping",
            description="VGA 偏左边界摆放：正向盲转左角前摆易裁剪，反向转安全",
            camera=cam_vga,
            true_dims_mm=(270.0, 95.0, 160.0),
            true_bottom_center_mm=crop_left_bc,
            pitch_deg=16.0,
            initial_yaw_deg=crop_left_yaw,
        ),
        SyntheticScene(
            name="crop_near_dmax",
            category="cropping",
            description="VGA 贴近最大视差上限 D96：大幅转出长角会超 94 px 或裁边",
            camera=cam_vga,
            true_dims_mm=near_dmax_dims,
            true_bottom_center_mm=near_dmax_bc,
            pitch_deg=15.0,
            initial_yaw_deg=12.0,
        ),
        SyntheticScene(
            name="crop_unrecoverable",
            category="cropping",
            description="VGA 严重越界/过近（应触发 reposition 而非硬转）",
            camera=cam_vga,
            true_dims_mm=unrec_dims,
            true_bottom_center_mm=unrec_bc,
            pitch_deg=14.0,
            initial_yaw_deg=10.0,
            expect_reposition=True,
        ),
        # --- 3. Ultra-thin side ---
        SyntheticScene(
            name="thin_36mm_vga",
            category="ultra_thin",
            description="VGA 极薄侧面 (280x36x170mm, 1.00m, yaw=6°)",
            camera=cam_vga,
            true_dims_mm=(280.0, 36.0, 170.0),
            true_bottom_center_mm=(0.0, 115.0, 1000.0),
            pitch_deg=20.0,
            initial_yaw_deg=6.0,
        ),
        SyntheticScene(
            name="thin_28mm_hd",
            category="ultra_thin",
            description="720p(分析用) 极薄侧面 (310x28x185mm, 1.45m, yaw=8°)",
            camera=cam_hd,
            true_dims_mm=(310.0, 28.0, 185.0),
            true_bottom_center_mm=(0.0, 145.0, 1450.0),
            pitch_deg=20.0,
            initial_yaw_deg=8.0,
        ),
        SyntheticScene(
            name="thin_12mm_unresolvable",
            category="ultra_thin",
            description="VGA 12mm 超薄件 @ 1.45m（正对窄面亦不足13x11窗，应提示换位置）",
            camera=cam_vga,
            true_dims_mm=(290.0, 12.0, 170.0),
            true_bottom_center_mm=(0.0, 130.0, 1450.0),
            pitch_deg=18.0,
            initial_yaw_deg=10.0,
            expect_reposition=True,
        ),
        # --- 4. Long distance ---
        SyntheticScene(
            name="far_2p1m_vga",
            category="long_distance",
            description="VGA 2.1m 远距箱体 (280x115x180mm, yaw=8°)",
            camera=cam_vga,
            true_dims_mm=(280.0, 115.0, 180.0),
            true_bottom_center_mm=(0.0, 190.0, 2100.0),
            pitch_deg=16.0,
            initial_yaw_deg=8.0,
        ),
        SyntheticScene(
            name="far_2p6m_hd",
            category="long_distance",
            description="720p(分析用) 2.6m 远距窄箱 (260x85x170mm, yaw=10°)",
            camera=cam_hd,
            true_dims_mm=(260.0, 85.0, 170.0),
            true_bottom_center_mm=(0.0, 220.0, 2600.0),
            pitch_deg=16.0,
            initial_yaw_deg=10.0,
        ),
        SyntheticScene(
            name="far_3p5m_reposition",
            category="long_distance",
            description="VGA 3.5m 极远目标（视差与窄边严重退化，应建议移近）",
            camera=cam_vga,
            true_dims_mm=(220.0, 75.0, 140.0),
            true_bottom_center_mm=(0.0, 260.0, 3500.0),
            pitch_deg=15.0,
            initial_yaw_deg=12.0,
            expect_reposition=True,
        ),
        # --- 5. Slight actual angle deviation ---
        SyntheticScene(
            name="angdev_overshoot_4p5",
            category="angle_deviation",
            description="VGA 存在 +4.5° 系统过转偏差且贴近边界悬崖",
            camera=cam_vga,
            true_dims_mm=(265.0, 90.0, 155.0),
            true_bottom_center_mm=(190.0, 105.0, 1040.0),
            pitch_deg=18.0,
            initial_yaw_deg=10.0,
            actual_yaw_error_deg=4.5,
            yaw_error_random_std_deg=1.2,
        ),
        SyntheticScene(
            name="angdev_underturn_4p0",
            category="angle_deviation",
            description="VGA 存在 -4.0° 欠转偏差的薄侧箱体",
            camera=cam_vga,
            true_dims_mm=(275.0, 48.0, 165.0),
            true_bottom_center_mm=(0.0, 115.0, 1080.0),
            pitch_deg=19.0,
            initial_yaw_deg=7.0,
            actual_yaw_error_deg=-4.0,
            yaw_error_random_std_deg=1.5,
        ),
        # --- 6. Adverse counterexamples (honest failure/tie cases!) ---
        SyntheticScene(
            name="ce_sys_disp_bias",
            category="adverse_counterexamples",
            description="反例1：未建模 +0.35 px 系统视差偏置（短基线下深度系统误差更显著）",
            camera=cam_vga,
            true_dims_mm=(250.0, 95.0, 160.0),
            true_bottom_center_mm=(0.0, 120.0, 1250.0),
            pitch_deg=18.0,
            initial_yaw_deg=8.0,
            disp_bias_px=0.35,
        ),
        SyntheticScene(
            name="ce_bad_init_model",
            category="adverse_counterexamples",
            description="反例2：上游初始观测模型严重失真（窄边高估 +55%，初偏航偏 +11°）",
            camera=cam_vga,
            true_dims_mm=(260.0, 55.0, 160.0),
            true_bottom_center_mm=(160.0, 110.0, 1050.0),
            pitch_deg=18.0,
            initial_yaw_deg=10.0,
            init_dim_rel_bias=(0.05, 0.55, -0.08),
            init_yaw_bias_deg=11.0,
        ),
        SyntheticScene(
            name="ce_occluded_narrow",
            category="adverse_counterexamples",
            description="反例3：未来帧窄面无纹理/局部遮挡（规划器无未来图，无法预知）",
            camera=cam_vga,
            true_dims_mm=(260.0, 90.0, 160.0),
            true_bottom_center_mm=(0.0, 115.0, 1120.0),
            pitch_deg=18.0,
            initial_yaw_deg=8.0,
            occluded_faces=("narrow_wall",),
        ),
        SyntheticScene(
            name="ce_near_square",
            category="adverse_counterexamples",
            description="反例4：近似正方形底面 (185x178x160mm)，相对可见性基线收益有限",
            camera=cam_vga,
            true_dims_mm=(185.0, 178.0, 160.0),
            true_bottom_center_mm=(0.0, 115.0, 1100.0),
            pitch_deg=18.0,
            initial_yaw_deg=20.0,
        ),
        SyntheticScene(
            name="ce_large_pivot_slip",
            category="adverse_counterexamples",
            description="反例5：转箱时箱底中心发生 55mm 横向滑移（违背底中心近似不动假设）",
            camera=cam_vga,
            true_dims_mm=(250.0, 95.0, 160.0),
            true_bottom_center_mm=(0.0, 115.0, 1100.0),
            pitch_deg=18.0,
            initial_yaw_deg=8.0,
            pivot_slip_fixed_mm=(55.0, -25.0),
            pivot_slip_std_mm=15.0,
        ),
    ]


def main() -> None:
    parser = argparse.ArgumentParser(description="OmniStereo V21 next_view synthetic benchmark")
    parser.add_argument(
        "--profile",
        choices=("short", "long"),
        default="short",
        help="Camera baseline profile: 'short' (default B=30.185mm) or 'long' (legacy B=90/100mm)",
    )
    parser.add_argument("--trials", type=int, default=6, help="Deterministic trials per scene (default 6)")
    args = parser.parse_args()

    t0 = time.perf_counter()
    scenes = build_benchmark_scenes(profile=args.profile)
    n_trials = int(args.trials)

    if args.profile == "short":
        cam_desc = "VGA(B=30.185, fx=fy=613.25) / 720p分析用(B=30.185, fx=fy=1060, 非高清标定)"
    else:
        cam_desc = "旧长基线对照 VGA(B=90, fx=620) / 720p(B=100, fx=1050)"

    print(f"=== OmniStereo V21 next_view 固定合成开发基准对照 [profile={args.profile}] ===")
    print(f"相机参数: {cam_desc}")
    print(f"单进程单线程 | 每工况试次: {n_trials} | 纯观测初值 + 独立LM后验求解（无真值初值泄漏）")
    print("声明：以下均为已知对应关系下的纯解析合成仿真结果，不代表实板/真机收益。\n")

    header = (
        f"{'分类':<23} {'工况':<24} | "
        f"{'方法':<13} | {'窄边%':>7} {'高度%':>7} {'中心距%':>7} {'最差4项%':>8} | "
        f"{'裁剪%':>6} {'双壁%':>6} {'达标%':>6} {'换位%':>5} {'均停':>4}"
    )
    print(header)
    print("-" * len(header))

    cat_records: dict[str, dict[str, list[dict]]] = {}
    for s_idx, scene in enumerate(scenes):
        res = evaluate_scene_across_policies(scene, n_trials=n_trials, base_seed=20270000 + s_idx * 100)
        cat_records.setdefault(scene.category, {k: [] for k in ("fixed_35", "visibility", "v21_next_view")})
        tag = scene.name + ("*" if scene.expect_reposition else "")
        for pname in ("fixed_35", "visibility", "v21_next_view"):
            r = res[pname]
            cat_records[scene.category][pname].append({"scene": scene, **r})
            print(
                f"{scene.category:<23} {tag:<24} | "
                f"{pname:<13} | {r['med_err_W_pct']:7.2f} {r['med_err_H_pct']:7.2f} "
                f"{r['med_err_D_pct']:7.2f} {r['med_worst4_pct']:8.2f} | "
                f"{r['clip_rate_pct']:6.1f} {r['both_walls_pct']:6.1f} "
                f"{r['pass4_rate_pct']:6.1f} {r['reposition_rate_pct']:5.0f} {r['avg_views']:4.2f}"
            )
        print("-" * len(header))

    print("\n注：带 * 号工况为应换位工况（单独计入右侧“应换位命中”，不混入可解误差均值）。")
    print("\n=== 按工况分类汇总（可原地求解工况误差均值 + 应换位命中率）===")
    print(
        f"{'分类':<24} | {'方法':<13} | {'可解':>4} | "
        f"{'窄边%':>7} {'高度%':>7} {'中心距%':>7} {'最差4项%':>8} | "
        f"{'裁剪%':>6} {'双壁%':>6} {'达标%':>6} | {'应换位命中':>9}"
    )
    print("-" * 116)
    for cat, pmap in cat_records.items():
        for pname in ("fixed_35", "visibility", "v21_next_view"):
            recs = pmap[pname]
            solvable = [r for r in recs if not r["scene"].expect_reposition]
            repos = [r for r in recs if r["scene"].expect_reposition]
            if solvable:
                w_m = float(np.mean([r["med_err_W_pct"] for r in solvable]))
                h_m = float(np.mean([r["med_err_H_pct"] for r in solvable]))
                d_m = float(np.mean([r["med_err_D_pct"] for r in solvable]))
                q_m = float(np.mean([r["med_worst4_pct"] for r in solvable]))
                c_m = float(np.mean([r["clip_rate_pct"] for r in solvable]))
                b_m = float(np.mean([r["both_walls_pct"] for r in solvable]))
                p_m = float(np.mean([r["pass4_rate_pct"] for r in solvable]))
            else:
                w_m = h_m = d_m = q_m = c_m = b_m = p_m = float("nan")
            repo_str = (
                f"{float(np.mean([r['reposition_rate_pct'] for r in repos])):5.1f}%({len(repos)})"
                if repos
                else "   N/A   "
            )
            print(
                f"{cat:<24} | {pname:<13} | {len(solvable):4d} | "
                f"{w_m:7.2f} {h_m:7.2f} {d_m:7.2f} {q_m:8.2f} | "
                f"{c_m:6.1f} {b_m:6.1f} {p_m:6.1f} | {repo_str:>9}"
            )
        print("-" * 116)

    elapsed = time.perf_counter() - t0
    peak_mib = get_peak_rss_mib()
    print(f"\n总耗时: {elapsed:.2f} s（上限 120 s） | 进程峰值内存: {peak_mib:.1f} MiB（上限 260 MiB）")


if __name__ == "__main__":
    main()
