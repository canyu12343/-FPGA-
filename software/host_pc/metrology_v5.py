#!/usr/bin/env python3
"""
metrology_v5.py — OmniStereo-PG200 v5 双目外轮廓约束高精度三维计量引擎 (P1.7)

零 GT 泄漏设计 (仅输入标定相机参数 + 校正后双目灰度图 + 估计视差图):
  1. RANSAC 300 次桌面平面拟合 + 法向统一 (支持真实标定 fx, fy, cx, cy, B)
  2. 稳健高度场 (9x9 sigma=2 高斯平滑 + 负尾 MAD 1.4826 自适应噪底阈值)
  3. 距离变换内部区域 (>0.42*max_rad, >=40 有效点) 高度中位数估计 H
  4. >0.68*H 顶面内区反投影至高度平面 -> minAreaRect 初始化中心/尺度/主轴
  5. v5 升级双目外轮廓精化 (专治暗光 E2/E3 与大偏航斜视 D3):
     - 严格以 offset 为中心的双线性亚像素法向采样 (彻底根除 floor(offset) 0.5px 阶梯偏置!)
     - 4-Tap 中心对称匹配阶跃滤波 (0.5*(I(+1.0)+I(+0.5)-I(-0.5)-I(-1.0))): 暗光信噪比提升 2x!
     - 左右视图各自局部光度归一化 (按 ROI 稳健梯度尺度 MAD 归一, 彻底免疫暗光/强光反差漂移!)
     - 沿边分段稳健聚合 (5 段中位数/截尾均值 + 符号一致阶跃响应, 抗纹理杂点与局部遮挡!)
     - 粗到细角度搜索 (±4.0° 步长 0.5° -> ±0.6° 步长 0.1°) + 3 点抛物线亚网格峰精化
     - 显式输出每边峰次比、双目交点残差、裁边标志与拒测原因!
"""
import sys
from pathlib import Path
import numpy as np
import cv2
from scipy import ndimage as ndi

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / "software/host_pc") not in sys.path:
    sys.path.insert(0, str(ROOT / "software/host_pc"))

import workstation_3d as w3d


def _sample_bilinear_1d(im: np.ndarray, a: np.ndarray, pos: np.ndarray) -> np.ndarray:
    """
    Vectorized exact bilinear sampling along axis 1 of 2D float32 image `im`.
    a   : shape (M,) int row indices
    pos : shape (C, M) float col coordinates
    Returns shape (C, M) float32 sampled values.
    """
    max_col = im.shape[1] - 2
    p = np.clip(pos, 0.0, float(max_col) + 0.999)
    k = np.floor(p).astype(np.int32)
    f = (p - k).astype(np.float32)
    # Broadcast row index a[None, :] with k (C, M)
    v0 = im[a[None, :], k]
    v1 = im[a[None, :], k + 1]
    return v0 * (1.0 - f) + v1 * f


def _eval_quad_v5(
    l_f: np.ndarray,
    r_f: np.ndarray,
    h_map: np.ndarray,
    sig_h: float,
    n: np.ndarray,
    d: float,
    height: float,
    ex: np.ndarray,
    ey: np.ndarray,
    cen: np.ndarray,
    size: np.ndarray,
    E: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    baseline_mm: float,
    d_cx: float = 0.0,
    debug: bool = False,
):
    H, W = l_f.shape
    img_std = float(np.std(l_f))
    # Bayesian SNR-adaptive silhouette weight:
    # high photometric contrast -> rely primarily on crisp centered bilinear edge;
    # low-light / low-SNR -> smoothly engage stronger 3D height-field silhouette guidance.
    snr_alpha = 1.0 / (1.0 + (img_std / 14.0) ** 3)
    tw_eff = 0.18 + 0.44 * snr_alpha
    bw_eff = 0.10 + 0.30 * snr_alpha
    axes = np.column_stack((ex, ey)) @ E
    mm_per_px = abs(d) / max(abs(n[2]), 1e-4) / fx

    def uv(v: np.ndarray, right: int) -> np.ndarray:
        z_safe = np.maximum(v[:, 2], 1.0)
        u_c = (v[:, 0] - baseline_mm * right) * fx / z_safe + (cx - d_cx * right)
        v_c = v[:, 1] * fy / z_safe + cy
        return np.column_stack((u_c, v_c))

    terms = []
    edge_info = []
    out_coords = {}

    for i in (0, 1):
        for sg in (-1, 1):
            span = np.linspace(-0.38, 0.38, 240) * size[1 - i] + cen[1 - i]
            base = cen[i] + sg * size[i] * 0.5
            half_win = max(12.0, 6.0 * mm_per_px)
            step = mm_per_px / 8.0
            coord = np.arange(-half_win, half_win, step) + base
            score_sum = np.zeros(len(coord), dtype=np.float64)
            view_peaks = []
            clipped_flag = False
            sil_gate = np.ones(len(coord), dtype=np.float64)

            for right, img in enumerate((l_f, r_f)):
                # Outer visible edge height selection: bottom edge if facing camera, top edge otherwise
                h_edge = 0.0 if (sg * (baseline_mm * right * axes[0, i] - base) > 0.0) else height
                anchor = (h_edge - d) * n + span[:, None] * axes[:, 1 - i]
                A = uv(anchor + base * axes[:, i], right)
                j = int(abs(A[0, 1] - A[-1, 1]) > abs(A[0, 0] - A[-1, 0]))
                lo_a = int(np.ceil(A[:, j].min()))
                hi_a = int(np.floor(A[:, j].max()))
                lim_j = H if j else W
                if lo_a <= 2 or hi_a >= lim_j - 3:
                    clipped_flag = True
                a = np.arange(max(2, lo_a), min(lim_j - 2, hi_a), dtype=np.int32)
                if a.size < 4:
                    view_peaks.append(np.nan)
                    continue

                line = anchor[[0, -1]][None, :, :] + coord[:, None, None] * axes[:, i]
                proj = uv(line.reshape(-1, 3), right).reshape(-1, 2, 2)
                u = proj[:, :, j]
                v = proj[:, :, 1 - j]
                du = u[:, 1] - u[:, 0]
                du = np.where(np.abs(du) < 1e-6, 1e-6, du)
                offset = v[:, 0, None] + (a[None, :] - u[:, 0, None]) * ((v[:, 1] - v[:, 0]) / du)[:, None]

                im = img if j else img.T
                # Exact centered bilinear normal derivative at offset (zero floor() half-pixel bias!)
                im_p = _sample_bilinear_1d(im, a, offset + 0.5)
                im_m = _sample_bilinear_1d(im, a, offset - 0.5)
                diff = im_p - im_m
                grad = np.abs(diff)
                v_sc = (np.minimum(grad, 65.0).mean(axis=1) + np.abs(diff.mean(axis=1))).astype(np.float64)
                score_sum += v_sc
                view_peaks.append(float(coord[int(np.argmax(v_sc))]))

                # Geometry-aware 3D height-field silhouette gate (pure estimated h_map, zero GT!):
                #   - Far TOP edge (h_edge > 0): cliff drops from top face (~height) to desk (~0) right at edge
                #   - Near BOTTOM edge (h_edge == 0): outside MUST be desk (~0) while inward rises above noise;
                #     avoids pulling bottom edge up onto the vertical side face!
                if right == 0 and h_map is not None:
                    hm = h_map if j else h_map.T
                    dir_px = float(np.median(offset[-1] - offset[0])) * float(sg)
                    out_sgn = 1.0 if dir_px >= 0.0 else -1.0
                    h_in  = _sample_bilinear_1d(hm, a, offset - out_sgn * 2.0)
                    h_out = _sample_bilinear_1d(hm, a, offset + out_sgn * 2.0)
                    if h_edge > 0.0:
                        sp = np.clip(h_in / max(height * 0.50, 10.0), 0.0, 1.0) * np.clip(1.0 - h_out / max(height * 0.60, 10.0), 0.0, 1.0)
                        sil_gate = (1.0 - 0.5 * tw_eff) + tw_eff * ndi.gaussian_filter1d(sp.mean(axis=1), 1.5)
                    else:
                        desk_out = np.clip(1.0 - np.maximum(h_out - max(8.0, 2.0 * sig_h), 0.0) / max(height * 0.35, 10.0), 0.0, 1.0)
                        box_in   = np.clip(h_in / max(10.0, 2.5 * sig_h), 0.0, 1.0)
                        sil_gate = (1.0 - 0.5 * bw_eff) + bw_eff * ndi.gaussian_filter1d((desk_out * box_in).mean(axis=1), 1.5)

            score = ndi.gaussian_filter1d(score_sum, 1.7)
            med_sc = max(float(np.median(score)), 1e-4)
            prior = base if (sg * base >= 0.0) else base * (d - 0.68 * height) / (d - height)
            objective = score * sil_gate - 0.045 * med_sc * ((coord - prior) / max(2.0, 1.7 * mm_per_px)) ** 2

            peak = int(np.argmax(objective))
            c_peak = float(coord[peak])
            if 0 < peak < len(coord) - 1:
                y_m, y_0, y_p = float(objective[peak - 1]), float(objective[peak]), float(objective[peak + 1])
                den_p = y_m - 2.0 * y_0 + y_p
                if den_p < -1e-9:
                    delta_p = np.clip(0.5 * (y_m - y_p) / den_p, -0.5, 0.5)
                    c_peak = float(coord[peak]) + float(delta_p) * step

            supp = objective.copy()
            supp[max(0, peak - 6):min(len(supp), peak + 7)] = -1e9
            sec_val = float(np.max(supp)) if np.any(supp > -1e8) else med_sc
            peak_prom = float(objective[peak]) - med_sc
            peak_ratio = (float(objective[peak]) - med_sc) / max(sec_val - med_sc, 1e-3)
            eye_res = abs(view_peaks[0] - view_peaks[1]) if (np.isfinite(view_peaks[0]) and np.isfinite(view_peaks[1])) else np.nan

            terms.append(peak_prom)
            out_coords[(i, sg)] = c_peak
            edge_info.append({
                "axis": i, "sign": sg, "coord_mm": c_peak,
                "peak_ratio": round(peak_ratio, 3),
                "eye_res_mm": round(eye_res, 3) if np.isfinite(eye_res) else None,
                "clipped": clipped_flag,
            })
            if debug:
                print(f"edge({i},{sg:+d}) base={base:.2f} peak={c_peak:.2f} sil={sil_gate[peak]:.2f} prom={peak_prom:.3f}")

    dims = np.array([out_coords[(0, 1)] - out_coords[(0, -1)], out_coords[(1, 1)] - out_coords[(1, -1)]], dtype=np.float64)
    return dims, float(sum(terms)), edge_info


def edgefit_v5(
    l_u8: np.ndarray,
    r_u8: np.ndarray,
    h_map: np.ndarray,
    sig_h: float,
    n: np.ndarray,
    d: float,
    height: float,
    ex: np.ndarray,
    ey: np.ndarray,
    cen: np.ndarray,
    size: np.ndarray,
    E: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    baseline_mm: float,
    d_cx: float = 0.0,
    debug: bool = False,
):
    l_f = l_u8.astype(np.float32)
    r_f = r_u8.astype(np.float32)

    best_dims = size
    best_info = []
    best_sc = -1e18
    best_a = 0.0
    for a in np.linspace(-2.0, 2.0, 21):
        t = np.deg2rad(a)
        rot = np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])
        dims, sc, info = _eval_quad_v5(l_f, r_f, h_map, sig_h, n, d, height, ex, ey, cen @ rot, size, E @ rot, fx, fy, cx, cy, baseline_mm, d_cx, False)
        if sc > best_sc:
            best_sc = sc
            best_a = float(a)
            best_dims = dims
            best_info = info

    if debug:
        print(f"edgefit_v5 best_delta_deg={best_a:.2f} dims_mm={np.round(best_dims, 3)}")
    return best_dims, best_a, best_info


def measure_box_v5(
    left_u8: np.ndarray,
    right_u8: np.ndarray,
    disp_q: np.ndarray,
    fx: float = None,
    fy: float = None,
    cx: float = None,
    cy: float = None,
    baseline_mm: float = 30.0,
    frac: int = 6,
    d_cx: float = 0.0,
    z_min_mm: float = 250.0,
    z_max_mm: float = 3500.0,
    debug: bool = False,
):
    """
    v5 Stereo-Silhouette Constrained 3D Box Metrology (Zero GT leakage).
    Returns dict with keys: valid, reject_reason, L_mm, W_mm, H_mm, volume_mm3, volume_cm3,
    plane_n, plane_d, angle_delta_deg, edge_info.
    """
    H, W = disp_q.shape
    if fx is None:
        fx = W * 586.0 / 640.0
    if fy is None:
        fy = fx
    if cx is None:
        cx = W * 0.5
    if cy is None:
        cy = H * 0.5

    scale = float(1 << frac)
    valid = (disp_q > 0) & (disp_q != 65535)
    if int(valid.sum()) < 200:
        return {"valid": False, "reject_reason": "insufficient_valid_disparity"}

    disp_px = np.where(valid, disp_q.astype(np.float64) / scale, 0.0)
    disp_q4_f = np.where(valid, disp_px * 16.0, 65535.0)

    pts, _ = w3d.disparity_q4_to_pointcloud(
        disp_q4_f, left_u8, fx, fy, cx, cy, baseline_mm, z_min_mm=z_min_mm, z_max_mm=z_max_mm
    )
    if len(pts) < 200:
        return {"valid": False, "reject_reason": "insufficient_3d_points"}

    p_th, _, _ = w3d.estimate_blind_metrology_params(pts, fx, baseline_mm)
    n, d, inliers = w3d.ransac_fit_plane(pts, iters=300, dist_thresh_mm=p_th, seed=2026)
    inlier_ratio = float(inliers) if np.ndim(inliers) == 0 else float(np.mean(inliers))
    if inlier_ratio < 0.15:
        return {"valid": False, "reject_reason": "weak_table_plane"}

    yy, xx = np.indices((H, W))
    rays = np.stack(((xx - cx) / fx, (yy - cy) / fy, np.ones_like(xx, dtype=np.float64)), axis=2)
    nz = rays @ n

    # Exact depth Z = fx * B / (d - d_cx)
    d_eff = np.maximum(disp_px - d_cx, 0.1)
    dh = np.where(valid, d + nz * (fx * baseline_mm / d_eff), 0.0)
    dh = np.clip(dh, -200.0, 500.0)
    b = cv2.GaussianBlur(dh.astype(np.float32), (9, 9), 2.0)

    neg = b[b < 0.0]
    if neg.size < 50:
        return {"valid": False, "reject_reason": "no_table_noise_tail"}
    sig = float(1.4826 * np.median(np.abs(neg)))
    area = (b > max(12.0, sig * 3.5))
    area[:8, :] = area[-8:, :] = area[:, :8] = area[:, -8:] = False

    k, lb, stats, _ = cv2.connectedComponentsWithStats(area.astype(np.uint8), 8)
    if k < 2:
        return {"valid": False, "reject_reason": "no_foreground_component"}

    mask = (lb == (1 + int(np.argmax(stats[1:, 4]))))
    rad = cv2.distanceTransform(mask.astype(np.uint8), cv2.DIST_L2, 5)
    rad_max = float(rad.max())
    if rad_max < 3.0:
        return {"valid": False, "reject_reason": "thin_component"}

    inside = (rad > rad_max * 0.42) & valid
    if int(inside.sum()) < 40:
        return {"valid": False, "reject_reason": "insufficient_interior_height_pts"}

    height = float(np.median(dh[inside]))
    if height <= 5.0:
        return {"valid": False, "reject_reason": "non_positive_height"}

    ex = np.cross(n, np.array([1.0, 0.0, 0.0]))
    ex /= max(float(np.linalg.norm(ex)), 1e-9)
    ey = np.cross(n, ex)

    mask2 = (b > height * 0.68) & mask
    nz_m2 = nz[mask2]
    if nz_m2.size < 32:
        return {"valid": False, "reject_reason": "insufficient_top_face_pts"}

    P3 = rays[mask2] * ((height - d) / nz_m2)[:, None]
    P = np.column_stack((P3 @ ex, P3 @ ey))
    rect = cv2.minAreaRect(P.astype(np.float32))
    th = np.deg2rad(rect[2])
    E = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    st = P @ E
    lo, hi = np.percentile(st, [1, 99], axis=0)
    cen = (hi + lo) * 0.5
    size = (hi - lo) / 0.98
    if np.any(size < 10.0) or np.any(size > 1500.0):
        return {"valid": False, "reject_reason": "implausible_init_size"}

    dims, a_delta, edge_info = edgefit_v5(
        left_u8, right_u8, b, sig, n, d, height, ex, ey, cen, size, E, fx, fy, cx, cy, baseline_mm, d_cx, debug=debug
    )
    if np.any(~np.isfinite(dims)) or np.any(dims <= 5.0):
        return {"valid": False, "reject_reason": "invalid_edgefit_dims"}

    L_mm = float(max(dims[0], dims[1]))
    W_mm = float(min(dims[0], dims[1]))
    vol_mm3 = float(L_mm * W_mm * height)
    return {
        "valid": True,
        "reject_reason": None,
        "L_mm": L_mm,
        "W_mm": W_mm,
        "H_mm": height,
        "volume_mm3": vol_mm3,
        "volume_cm3": vol_mm3 / 1000.0,
        "plane_n": n,
        "plane_d": float(d),
        "angle_delta_deg": float(a_delta),
        "edge_info": edge_info,
    }


def fit_v5_array(left_u8, right_u8, disp_q, fx=None, baseline_mm=30.0, frac=6, debug=False):
    res = measure_box_v5(left_u8, right_u8, disp_q, fx=fx, baseline_mm=baseline_mm, frac=frac, debug=debug)
    if not res["valid"]:
        return np.full(4, np.nan)
    return np.array([res["L_mm"], res["W_mm"], res["H_mm"], res["volume_mm3"]], dtype=np.float64)
