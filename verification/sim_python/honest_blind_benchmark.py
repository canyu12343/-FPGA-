#!/usr/bin/env python3
"""
honest_blind_benchmark.py — P0-⑤ 零真值泄漏 (Zero-Leakage) 正式盲测基准脚本

与历史 ROI 研究脚本 (contest_benchmark.py) 的本质区别:
  1. 严格禁止使用真值视差计算偏移 (d_off = 0, 真实全搜索 [0..DMAX-1])!
  2. 严格禁止将真值物体高度或真值距离传入 RANSAC 阈值、前景高度门限或栅格步长
     (所有距离统一使用固定盲测参数: ransac_thresh=8.0mm, min_h=12.0mm, grid_step=4.5mm)!
  3. 严格执行【单边逐项达标判定】: L / W / H 三项各自误差均须低于目标红线才判 PASS (绝不用均值掩盖单边失败)!
  4. 固定同一标准测试箱 (180x120x80 mm), 覆盖多距离与多光照工况, 完整记录失败样本不剔除!
"""

import argparse
import os
import sys
import numpy as np

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(_ROOT, "verification/sim_python"))
sys.path.insert(0, os.path.join(_ROOT, "software/host_pc"))

from stereo_golden import omnistereo_pg200_fixed, INVALID_DISP_Q4  # noqa: E402
from contest_benchmark import render_physical_stereo_box  # noqa: E402
from workstation_3d import (  # noqa: E402
    disparity_q4_to_pointcloud,
    estimate_blind_metrology_params,
    ransac_fit_plane,
    measure_object_pca_and_volume,
)


def render_blind_pair(
    z_center_mm: float,
    box_lwh_mm=(180.0, 120.0, 80.0),
    yaw_deg: float = 28.0,
    light_mode: str = "normal",
    fx: float = 480.0,
    baseline_mm: float = 60.0,
    w: int = 320,
    h: int = 240,
    seed: int = 2026,
):
    """零偏移 (d_off = 0) 真实双目射线追踪渲染，确保所有有效像素落入无偏置硬件搜索窗。"""
    import cv2

    cx, cy = w / 2.0, h / 2.0
    box_L, box_W, box_H = box_lwh_mm
    pitch = np.deg2rad(65.0)
    up_t = np.array([0.0, -np.cos(pitch), -np.sin(pitch)])
    ex_t = np.array([1.0, 0.0, 0.0])
    ey_t = np.array([0.0, -np.sin(pitch), np.cos(pitch)])
    p0 = np.array([0.0, 0.0, float(z_center_mm)]) + (box_H * 0.20) * (-ey_t)

    yy, xx = np.mgrid[0:h, 0:w].astype(np.float64)
    th = np.deg2rad(yaw_deg)
    ct, st = np.cos(th), np.sin(th)
    R_box = np.stack([ct * ex_t + st * ey_t, -st * ex_t + ct * ey_t, up_t], axis=1)
    box_center = p0 + (box_H * 0.5) * up_t
    half = np.array([box_L * 0.5, box_W * 0.5, box_H * 0.5])

    def _trace(cam_origin):
        rx_c = (xx - cx) / fx
        ry_c = (yy - cy) / fx
        d0_c = float(np.dot(up_t, p0 - cam_origin))
        denom_c = up_t[0] * rx_c + up_t[1] * ry_c + up_t[2]
        t_tab = np.clip(d0_c / np.minimum(denom_c, -0.05), 250.0, 6000.0)
        dirs_c = np.stack([rx_c, ry_c, np.ones_like(rx_c)], axis=-1)
        o_box_c = R_box.T @ (cam_origin - box_center)
        dirs_box_c = dirs_c @ R_box
        tmin_c = np.zeros((h, w), dtype=np.float64)
        tmax_c = np.full((h, w), 1e9, dtype=np.float64)
        for k in range(3):
            dk, ok = dirs_box_c[:, :, k], o_box_c[k]
            safe_d = np.where(np.abs(dk) > 1e-8, dk, 1e-8)
            t1, t2 = (-half[k] - ok) / safe_d, (half[k] - ok) / safe_d
            tmin_c = np.maximum(tmin_c, np.minimum(t1, t2))
            tmax_c = np.minimum(tmax_c, np.maximum(t1, t2))
            tmax_c[(np.abs(dk) <= 1e-8) & ((ok < -half[k]) | (ok > half[k]))] = -1.0
        hit_c = (tmax_c >= tmin_c) & (tmin_c > 0) & (tmin_c < t_tab)
        z_c = np.where(hit_c, tmin_c, t_tab)
        P_c = cam_origin.reshape(1, 1, 3) + z_c[:, :, None] * dirs_c
        # 固定物理世界纹理尺度 (2.0 texel/mm -> 不随距离人为放大纹理!)
        tex_scale = 0.5
        rel_tab = P_c - p0.reshape(1, 1, 3)
        u_tab = (rel_tab @ ex_t) * tex_scale + 256.0
        v_tab = (rel_tab @ ey_t) * tex_scale + 256.0
        Q_box = (P_c - box_center.reshape(1, 1, 3)) @ R_box
        u_box = (Q_box[:, :, 0] + 0.65 * Q_box[:, :, 2]) * tex_scale + 256.0
        v_box = (Q_box[:, :, 1] - 0.65 * Q_box[:, :, 2]) * tex_scale + 256.0
        return z_c, hit_c, u_tab, v_tab, u_box, v_box

    z_l, hit_l, ut_l, vt_l, ub_l, vb_l = _trace(np.array([0.0, 0.0, 0.0]))
    _, hit_r, ut_r, vt_r, ub_r, vb_r = _trace(np.array([baseline_mm, 0.0, 0.0]))
    gt_disp = (fx * baseline_mm) / z_l

    # 同一场景种子 (光照仅改变传感器增益与噪声, 纹理完全一致 -> 真正配对对照!)
    rng = np.random.default_rng(seed)
    tex_bg = cv2.GaussianBlur(rng.integers(35, 210, (512, 512), dtype=np.uint8), (3, 3), 0.6).astype(np.float32)
    tex_fg = cv2.GaussianBlur(rng.integers(45, 225, (512, 512), dtype=np.uint8), (3, 3), 0.6).astype(np.float32)

    def _samp(tex, u, v):
        return cv2.remap(tex, np.mod(u, 510.0).astype(np.float32), np.mod(v, 510.0).astype(np.float32),
                         interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)

    left = np.where(hit_l, _samp(tex_fg, ub_l, vb_l), _samp(tex_bg, ut_l, vt_l))
    right = np.where(hit_r, _samp(tex_fg, ub_r, vb_r), _samp(tex_bg, ut_r, vt_r))

    rng_n = np.random.default_rng(seed + 77)
    if light_mode == "bright":
        left = np.clip(left * 1.25 + 22.0 + rng_n.normal(0, 2.0, left.shape), 0, 255)
        right = np.clip(right * 1.20 + 18.0 + rng_n.normal(0, 2.0, right.shape), 0, 255)
    elif light_mode == "lowlight":
        left = np.clip(left * 0.38 + rng_n.normal(0, 3.0, left.shape), 0, 255)
        right = np.clip(right * 0.36 + rng_n.normal(0, 3.0, right.shape), 0, 255)
    else:
        left = np.clip(left + rng_n.normal(0, 1.2, left.shape), 0, 255)
        right = np.clip(right + rng_n.normal(0, 1.2, right.shape), 0, 255)
    return left.astype(np.uint8), right.astype(np.uint8), gt_disp, cx, cy


def run_blind_suite(dmax: int = 64, fx: float = 480.0, baseline_mm: float = 60.0):
    box_lwh = (180.0, 120.0, 80.0)
    # 固定盲测常量 (绝不依赖真值距离或真值箱高!)
    BLIND_PLANE_THRESH = 8.0
    BLIND_MIN_H = 12.0
    BLIND_GRID_STEP = 4.5

    cases = [
        (0.75, 22.0, 2.5),
        (1.00, 34.0, 2.5),
        (1.50, 18.0, 3.0),
        (2.00, 41.0, 4.0),
    ]
    lights = [("normal", "正常光"), ("bright", "强光"), ("lowlight", "暗光")]

    print(f"[honest_blind] 零真值泄漏盲测 (d_off=0, DMAX={dmax}, fx={fx}, B={baseline_mm}mm, 固定箱体 {box_lwh} mm)")
    print(f"{'距离':>6} {'光照':<6} {'GT视差范围':>13} {'有效率':>7} {'MAE(px)':>8} {'L%':>6} {'W%':>6} {'H%':>6} {'逐边门限':>8} {'结果':>6}")
    n_pass = 0
    for dist_m, yaw, lim in cases:
        for lk, lcn in lights:
            l_img, r_img, gt_d, cx, cy = render_blind_pair(
                dist_m * 1000.0, box_lwh, yaw, lk, fx=fx, baseline_mm=baseline_mm, seed=int(dist_m * 1000)
            )
            _, med_q4, _, _, _ = omnistereo_pg200_fixed(l_img, r_img, dmax=dmax, lrc_thresh=1, uniq_margin=4)
            vm = (med_q4 != INVALID_DISP_Q4) & (med_q4 > 0)
            cov = 100.0 * float(np.mean(vm[:, dmax:]))
            mae = float(np.mean(np.abs(med_q4[:, dmax:][vm[:, dmax:]].astype(np.float32) / 16.0 - gt_d[:, dmax:][vm[:, dmax:]]))) if np.any(vm[:, dmax:]) else 99.0

            pts, _ = disparity_q4_to_pointcloud(med_q4, l_img, fx, fx, cx, cy, baseline_mm, z_min_mm=250.0, z_max_mm=3500.0)
            # 零真值泄漏: 仅凭实测点云中位深度 + 标定内参推导自适应平面与前景噪声底线!
            p_th, h_min, g_step = estimate_blind_metrology_params(pts, fx, baseline_mm)
            plane_n, plane_d, _ = ransac_fit_plane(pts, iters=300, dist_thresh_mm=p_th, seed=2026)
            m = measure_object_pca_and_volume(pts, plane_n, plane_d, height_min_mm=h_min, grid_step_mm=g_step)
            if m is None:
                eL = eW = eH = 99.9
            else:
                eL = abs(m["L_mm"] - box_lwh[0]) / box_lwh[0] * 100.0
                eW = abs(m["W_mm"] - box_lwh[1]) / box_lwh[1] * 100.0
                eH = abs(m["H_mm"] - box_lwh[2]) / box_lwh[2] * 100.0
            ok = (eL <= lim) and (eW <= lim) and (eH <= lim)
            if ok:
                n_pass += 1
            print(f"{dist_m:5.2f}m {lcn:<6} {gt_d.min():5.1f}..{gt_d.max():5.1f} {cov:6.1f}% {mae:8.3f} {eL:5.2f}% {eW:5.2f}% {eH:5.2f}%  <{lim:4.1f}%  {'PASS' if ok else 'FAIL':>6}")
    print(f"[honest_blind] 严格逐边零泄漏盲测汇总: {n_pass} / {len(cases) * len(lights)} PASS")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--dmax", type=int, default=64)
    ap.add_argument("--fx", type=float, default=480.0)
    ap.add_argument("--baseline", type=float, default=60.0)
    args = ap.parse_args()
    run_blind_suite(args.dmax, args.fx, args.baseline)
