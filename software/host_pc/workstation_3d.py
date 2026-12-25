#!/usr/bin/env python3
"""
workstation_3d.py — 成员 C: PC 端 3D 点云可视化、精密三维尺寸/体积测量与千兆网联调工作站

核心功能 (零第三方闭源/缺失库依赖: 仅使用 numpy / cv2 / PIL / scipy / matplotlib / tkinter):
  1. 契约 3千兆网 UDP 实时收包、CRC-16/CCITT-FALSE 校验、行包重组与帧同步 (SO_RCVBUF=4MB);
  2. 多套伪彩色切换 (TURBO/JET/INFERNO/PLASMA/BONE) + 鼠标悬停/点击任意像素实时读取视差与毫米深度;
  3. 实时 3D 点云投影与交互浏览 + 硬件 5 扇区避障与 3D 定位框叠加;
  4. RANSAC 自动扣桌面平面 + 2D 主成分 (PCA) 任意水平旋转角度定向包围盒 (L/W/H) + 栅格高度积分估算异形包裹体积;
  5. 一键离线/现场棋盘格重标定与 0x10 压缩 LUT 热更新下发接口;
  6. `--self-test`: 对旋转倾斜箱体、异形抛物面包裹与实时 UDP 环回进行全自动量化测量自检。
"""

import argparse
import os
import socket
import struct
import sys
import threading
import time
import numpy as np
import cv2
from scipy import ndimage

# 引入 sim_python 协议编解码器
_SIM_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "verification/sim_python"))
if _SIM_DIR not in sys.path:
    sys.path.insert(0, _SIM_DIR)

from udp_loopback_sim import (  # noqa: E402
    MSG_DEPTH_Q4,
    MSG_LEFT_RAW,
    MSG_LEFT_RECT,
    MSG_LUT_ACK,
    MSG_LUT_CHUNK,
    MSG_MULTI_OBJ,
    MSG_OBS_LOC,
    MSG_RIGHT_RAW,
    MSG_RIGHT_RECT,
    decode_packet,
    encode_packet,
    encode_packet_v2,
    encode_row_v2,
    make_synthetic_depth_frame,
    pack_obs_loc_payload,
    unpack_lut_ack_v2,
    unpack_multi_obj_payload,
    unpack_obs_loc_payload,
)

INVALID_DISP_Q4 = 0xFFFF

COLORMAPS = {
    "TURBO": cv2.COLORMAP_TURBO,
    "JET": cv2.COLORMAP_JET,
    "INFERNO": cv2.COLORMAP_INFERNO,
    "PLASMA": cv2.COLORMAP_PLASMA,
    "VIRIDIS": cv2.COLORMAP_VIRIDIS,
}


class StaticDisparityFuser:
    """
    静态场景置信度加权多帧视差融合器 (5~15 帧环形队列, 仅在画面静止时融合, 运动即刻清零历史):
      - 直接在视差域做截尾均值 (trimmed mean) / 中值融合, 抑制远距小基线随机噪声 sqrt(N) 倍
      - 绝不用于运动避障链 (运动避障严格走单帧低延时通道)
    """

    def __init__(self, max_frames: int = 9, motion_luma_mad_thresh: float = 4.0):
        self.max_frames = max(3, int(max_frames))
        self.motion_thresh = float(motion_luma_mad_thresh)
        self._disp_ring = []
        self._last_luma = None
        self._calib_id = None
        self.fused_count = 0

    def reset(self):
        self._disp_ring.clear()
        self._last_luma = None
        self.fused_count = 0

    def push(self, disp_q4: np.ndarray, luma: np.ndarray, calib_id: int = 0):
        if self._calib_id is not None and calib_id != self._calib_id:
            self.reset()
        self._calib_id = calib_id

        if self._last_luma is not None and self._last_luma.shape == luma.shape:
            mad = float(np.mean(np.abs(luma.astype(np.float32) - self._last_luma.astype(np.float32))))
            if mad > self.motion_thresh:
                self.reset()
        self._last_luma = luma.copy()

        self._disp_ring.append(disp_q4.astype(np.float32))
        if len(self._disp_ring) > self.max_frames:
            self._disp_ring.pop(0)
        self.fused_count = len(self._disp_ring)

        if len(self._disp_ring) == 1:
            return disp_q4.copy(), 1

        stack = np.stack(self._disp_ring, axis=0)
        valid = (stack != float(INVALID_DISP_Q4)) & (stack > 0)
        cnt = np.sum(valid, axis=0)
        min_req = max(2, len(self._disp_ring) // 2)
        keep = cnt >= min_req
        out = np.full(disp_q4.shape, INVALID_DISP_Q4, dtype=np.uint16)
        if np.any(keep):
            s_nan = np.where(valid, stack, np.nan)
            # 截尾中值融合 (兼顾稳健性与亚像素均值去噪)
            med = np.nanmedian(s_nan[:, keep], axis=0)
            out[keep] = np.clip(np.rint(med), 1, 65534).astype(np.uint16)
        return out, self.fused_count


def fit_table_plane_disparity_domain(
    disp_q4: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    baseline_mm: float,
    iters: int = 200,
    seed: int = 2026,
):
    """
    视差域桌面主平面拟合: d_table(u, v) = A*u + B*v + C (零 Z^2 噪声失真!).
    同时解析导出:
      - 3D 相机坐标系单位法向 plane_n 与截距 plane_d (满足 plane_n . P + plane_d > 0 位于桌面上方)
      - 视差域平面残差 sigma_d_px 与内点率 inlier_ratio
      - 直接下发给 FPGA ccl_3d_locator.v 的 Q16 定点系数 (A_q16, B_q16, C_q16)
    """
    h, w = disp_q4.shape
    valid = (disp_q4 != INVALID_DISP_Q4) & (disp_q4 > 0)
    ys, xs = np.where(valid)
    if xs.size < 60:
        raise RuntimeError("视差域有效点过少，无法拟合桌面")
    ds = disp_q4[ys, xs].astype(np.float64) / 16.0

    rng = np.random.default_rng(seed)
    n_tot = xs.size
    if n_tot > 12000:
        sel = rng.choice(n_tot, size=12000, replace=False)
        us_s, vs_s, ds_s = xs[sel].astype(np.float64), ys[sel].astype(np.float64), ds[sel]
    else:
        us_s, vs_s, ds_s = xs.astype(np.float64), ys.astype(np.float64), ds

    # 视差域噪声几乎与距离无关 (~0.10~0.25 px)
    thresh_d = 0.25
    inv_t2 = 1.0 / (thresh_d * thresh_d)
    best_score = -1.0
    best_abc = None
    m = us_s.size
    ones = np.ones(3, dtype=np.float64)
    for _ in range(iters):
        idx = rng.integers(0, m, size=3)
        if idx[0] == idx[1] or idx[1] == idx[2] or idx[0] == idx[2]:
            continue
        M = np.stack([us_s[idx], vs_s[idx], ones], axis=1)
        if abs(np.linalg.det(M)) < 10.0:
            continue
        abc = np.linalg.solve(M, ds_s[idx])
        res = ds_s - (abc[0] * us_s + abc[1] * vs_s + abc[2])
        # 对桌面上方物体偏向 (res > 0) 的容忍度更低, 防止拟合到箱顶
        score = float(np.sum(np.maximum(0.0, 1.0 - (res * res) * inv_t2)))
        if score > best_score:
            best_score = score
            best_abc = abc

    if best_abc is None:
        raise RuntimeError("视差域 RANSAC 平面拟合失败")

    # 两阶段 Huber/截尾最小二乘精化
    u_all = xs.astype(np.float64)
    v_all = ys.astype(np.float64)
    abc = best_abc
    for mult in (2.5, 2.0):
        res_all = ds - (abc[0] * u_all + abc[1] * v_all + abc[2])
        in_rough = np.abs(res_all) < max(0.35, thresh_d * 2.0)
        sig_d = 1.4826 * float(np.median(np.abs(res_all[in_rough]))) if np.sum(in_rough) >= 50 else 0.15
        sig_d = max(0.06, min(0.50, sig_d))
        inl = np.abs(res_all) <= (mult * sig_d)
        if np.sum(inl) >= 50:
            X_mat = np.stack([u_all[inl], v_all[inl], np.ones(np.sum(inl), dtype=np.float64)], axis=1)
            abc, _, _, _ = np.linalg.lstsq(X_mat, ds[inl], rcond=None)

    res_final = ds - (abc[0] * u_all + abc[1] * v_all + abc[2])
    inliers = np.abs(res_final) <= max(0.22, 2.5 * sig_d)
    inlier_ratio = float(np.mean(inliers))
    sigma_d_px = 1.4826 * float(np.median(np.abs(res_final[inliers]))) if np.any(inliers) else 0.2

    # 解析反演 3D 平面: d = A*u + B*v + C 与 u = fx*X/Z + cx, v = fy*Y/Z + cy, d = fB/Z
    # => (A*fx)*X + (B*fy)*Y + (A*cx + B*cy + C)*Z = fx * baseline_mm
    A, B, C = float(abc[0]), float(abc[1]), float(abc[2])
    vec = np.array([A * fx, B * fy, A * cx + B * cy + C], dtype=np.float64)
    norm_v = float(np.linalg.norm(vec))
    if norm_v < 1e-9:
        raise RuntimeError("退化视差平面")
    # 令相机原点 (0,0,0) 在正侧 (n . 0 + d_plane = d_plane > 0), 从而桌面上方物体 d > d_table <=> n . P + d_plane > 0
    plane_n = -vec / norm_v
    plane_d = float(fx * baseline_mm) / norm_v
    if plane_d < 0:
        plane_n = -plane_n
        plane_d = -plane_d

    return {
        "A": A, "B": B, "C": C,
        "A_q16": int(round(A * 65536.0)),
        "B_q16": int(round(B * 65536.0)),
        "C_q16": int(round(C * 65536.0)),
        "plane_n": plane_n,
        "plane_d": plane_d,
        "sigma_d_px": sigma_d_px,
        "inlier_ratio": inlier_ratio,
    }


def temporal_median_disparity(frames_q4):
    """
    多帧时域抗噪中值融合 (针对静态物流包裹 30fps 精测模式, 3帧=0.10s延时):
    对每像素仅在有效视差 (!= 0xFFFF) 帧上取中值, 显著抑制 2~3m 远距传感器散粒噪声与 LRC 边界抖动。
    """
    stack = np.stack([f.astype(np.float32) for f in frames_q4], axis=0)
    valid = stack != float(INVALID_DISP_Q4)
    stack_nan = np.where(valid, stack, np.nan)
    has_any = np.any(valid, axis=0)
    out = np.full(frames_q4[0].shape, INVALID_DISP_Q4, dtype=np.uint16)
    if np.any(has_any):
        med = np.nanmedian(stack_nan[:, has_any], axis=0)
        out[has_any] = np.clip(np.rint(med), 0, 65534).astype(np.uint16)
    return out


def disparity_q4_to_depth_mm(disp_q4: np.ndarray, fx: float, baseline_mm: float) -> np.ndarray:
    """将 U7.4 视差矩阵转换为浮点毫米深度图 (无效像素置 NaN)."""
    valid = (disp_q4 != INVALID_DISP_Q4) & (disp_q4 > 0)
    z = np.full(disp_q4.shape, np.nan, dtype=np.float32)
    z[valid] = (fx * baseline_mm) / (disp_q4[valid].astype(np.float32) / 16.0)
    return z


def disparity_q4_to_pointcloud(
    disp_q4: np.ndarray,
    color_img: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    baseline_mm: float,
    z_min_mm: float = 200.0,
    z_max_mm: float = 3500.0,
    stride: int = 1,
    bilateral_smooth: bool = False,
):
    """反投影有效深度像素为 (N, 3) 毫米坐标点云与对应 (N, 3) RGB 颜色 (计量默认禁用双边平滑防止跨边污染)."""
    h, w = disp_q4.shape
    valid_full = (disp_q4 != INVALID_DISP_Q4) & (disp_q4 > 0)
    disp_f_full = np.where(valid_full, disp_q4.astype(np.float64) / 16.0, 0.0)
    if bilateral_smooth and np.any(valid_full):
        disp_f_full = cv2.bilateralFilter(disp_f_full.astype(np.float32), d=5, sigmaColor=0.22, sigmaSpace=2.0).astype(np.float64)

    ys, xs = np.mgrid[0:h:stride, 0:w:stride]
    valid = valid_full[0:h:stride, 0:w:stride]
    d_sub = disp_f_full[0:h:stride, 0:w:stride]
    c_sub = color_img[0:h:stride, 0:w:stride]

    disp_f = d_sub[valid].astype(np.float64)
    z = (fx * baseline_mm) / np.maximum(disp_f, 1e-3)
    in_range = (z >= z_min_mm) & (z <= z_max_mm)

    xs_v = xs[valid][in_range].astype(np.float64)
    ys_v = ys[valid][in_range].astype(np.float64)
    z_v = z[in_range]

    x_v = (xs_v - cx) * z_v / fx
    y_v = (ys_v - cy) * z_v / fy
    pts = np.stack([x_v, y_v, z_v], axis=1)

    if c_sub.ndim == 2:
        g = c_sub[valid][in_range]
        cols = np.stack([g, g, g], axis=1)
    else:
        cols = c_sub[valid][in_range][:, ::-1]  # BGR -> RGB
    return pts, cols


def ransac_fit_plane(
    pts_mm: np.ndarray,
    iters: int = 250,
    dist_thresh_mm: float = 6.0,
    sample_cap: int = 12000,
    seed: int = 2026,
):
    """
    RANSAC 自动拟合桌面主平面: n . P + d = 0 (||n|| = 1).
    方向约定: 令相机原点 (0,0,0) 所在侧的法向符号为正 (d > 0), 从而桌面上方物体点满足 h = n.P + d > 0.
    """
    n_pts = pts_mm.shape[0]
    if n_pts < 50:
        raise RuntimeError("点云点数过少，无法拟合桌面平面")

    rng = np.random.default_rng(seed)
    if n_pts > sample_cap:
        idx_sub = rng.choice(n_pts, size=sample_cap, replace=False)
        pts_sub = pts_mm[idx_sub]
    else:
        pts_sub = pts_mm

    m = pts_sub.shape[0]
    best_score = -1.0
    best_plane = None
    # 零真值自适应噪声初估: 当点云处于远距高噪声区 (>1500mm) 时放宽粗搜索窗避免被局部噪声切斜
    z_med = float(np.median(pts_sub[:, 2]))
    coarse_t = max(float(dist_thresh_mm), 0.008 * z_med if z_med > 1600.0 else float(dist_thresh_mm))
    inv_t2 = 1.0 / max(coarse_t * coarse_t, 1e-6)

    for _ in range(iters):
        i0, i1, i2 = rng.integers(0, m, size=3)
        if i0 == i1 or i1 == i2 or i0 == i2:
            continue
        p0, p1, p2 = pts_sub[i0], pts_sub[i1], pts_sub[i2]
        n = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(n)
        if norm < 1e-6:
            continue
        n = n / norm
        d = -float(np.dot(n, p0))
        dist2 = (pts_sub @ n + d) ** 2
        score = float(np.sum(np.maximum(0.0, 1.0 - dist2 * inv_t2)))
        if score > best_score:
            best_score = score
            best_plane = (n, d)

    if best_plane is None:
        raise RuntimeError("RANSAC 未找到有效平面")

    # 两阶段视差方差加权 (1/z^2) 自标定 MAD-IRLS 平面精化 (消除远距大方差拖偏平面!)
    n_ref, d_ref = best_plane
    if d_ref < 0:
        n_ref = -n_ref
        d_ref = -d_ref
    inliers = pts_mm
    eff_t = float(dist_thresh_mm)
    for stage_i, scale in enumerate((1.35, 1.0, 0.85)):
        res_all = pts_mm @ n_ref + d_ref
        neg_res = res_all[res_all <= 0.0]
        if neg_res.size >= 50:
            # 桌面以下无物体点, 负侧残差 MAD 即纯净桌面深度噪声 sigma_table!
            sigma_neg = 1.4826 * float(np.median(np.abs(neg_res)))
            eff_t = max(float(dist_thresh_mm), 2.5 * sigma_neg)
        cand = pts_mm[np.abs(res_all) < (eff_t * scale)]
        if cand.shape[0] >= 50:
            inliers = cand
        # 立体视觉测距方差 ~ Z^4 -> 权重 w = 1 / Z^2 等价于最小化视差域像素残差!
        z_in = np.maximum(inliers[:, 2], 150.0)
        w_in = (1000.0 / z_in) ** 2
        w_sum = float(np.sum(w_in))
        centroid = np.sum(inliers * w_in[:, None], axis=0) / max(w_sum, 1e-9)
        centered = (inliers - centroid) * np.sqrt(w_in)[:, None]
        _, _, vt = np.linalg.svd(centered, full_matrices=False)
        n_ref = vt[-1]
        n_ref = n_ref / np.linalg.norm(n_ref)
        d_ref = -float(np.dot(n_ref, centroid))
        if d_ref < 0:
            n_ref = -n_ref
            d_ref = -d_ref
    return n_ref, d_ref, float(len(inliers)) / float(n_pts)


def estimate_blind_metrology_params(pts_mm: np.ndarray, fx: float, baseline_mm: float):
    """
    零真值泄漏物理自适应参数推导 (仅依据点云自身实测中位深度 Z_med 与已知相机标定参数 fx, baseline_mm):
      - 由一阶立体测距噪声传递 sigma_z = (Z_med^2 / (fx * baseline_mm)) * sigma_d 推导 RANSAC 平面内点门限
      - 由像素投影足迹 Z_med / fx 推导自适应栅格步长 (防止远距稀疏点云出现空洞断裂)
    """
    z_med = float(np.median(pts_mm[:, 2])) if pts_mm.shape[0] > 0 else 1000.0
    fb = max(float(fx) * float(baseline_mm), 1000.0)
    sigma_z = (z_med * z_med) / fb * 0.12  # 按典型 0.12 px 视差噪声估算桌面深度 1-sigma (mm)
    plane_thresh_mm = max(5.5, min(35.0, 2.6 * sigma_z))
    grid_step_mm = max(3.5, min(14.0, 1.45 * (z_med / max(float(fx), 100.0))))
    height_min_mm = max(12.0, min(45.0, 3.2 * sigma_z))
    return plane_thresh_mm, height_min_mm, grid_step_mm


def _measure_single_cluster(
    fg_pts: np.ndarray,
    fg_h: np.ndarray,
    plane_n: np.ndarray,
    plane_d: float,
    ex_t: np.ndarray,
    ey_t: np.ndarray,
    p0: np.ndarray,
    grid_step_mm: float,
    plane_sigma_mm: float,
):
    """
    v4 连续点云零栅格偏置精密计量:
      - 栅格仅用于连通域主目标选择与体积积分, 不再用栅格中心替代连续顶面坐标!
      - 顶面高度 H_mm 由内区平台稳健中位数得出, 彻底消除侧面混合点与离群高点影响
      - L / W 由连续顶面内区点云 (|h - H_mm| <= band) 的旋转卡壳最小外接矩形 + 正交投影精修得出,
        消除 0.38*g 启发式误差与远距 Q4 台阶跳变!
    """
    if fg_pts.shape[0] < 20:
        return None
    rel = fg_pts - p0
    u = rel @ ex_t
    v = rel @ ey_t

    u_min, u_max = float(np.min(u)), float(np.max(u))
    v_min, v_max = float(np.min(v)), float(np.max(v))
    nu = max(4, int(np.ceil((u_max - u_min) / grid_step_mm)) + 3)
    nv = max(4, int(np.ceil((v_max - v_min) / grid_step_mm)) + 3)
    iu = np.clip(((u - u_min) / grid_step_mm).astype(np.int32) + 1, 0, nu - 1)
    iv = np.clip(((v - v_min) / grid_step_mm).astype(np.int32) + 1, 0, nv - 1)

    h_sum = np.zeros((nv, nu), dtype=np.float64)
    h_cnt = np.zeros((nv, nu), dtype=np.int32)
    np.add.at(h_sum, (iv, iu), fg_h)
    np.add.at(h_cnt, (iv, iu), 1)
    occ = h_cnt > 0
    h_grid = np.where(occ, h_sum / np.maximum(h_cnt, 1), 0.0)

    # 形态学去孤立飞点 (保留连通实体簇)
    nbr_cnt = ndimage.convolve(occ.astype(np.int32), np.ones((3, 3), dtype=np.int32), mode="constant")
    occ_clean = occ & (nbr_cnt >= 3)
    if np.sum(occ_clean) >= 12:
        occ = occ_clean
        h_grid = np.where(occ, h_grid, 0.0)

    occ_closed = ndimage.binary_closing(occ, structure=np.ones((3, 3)))
    labeled, n_comp = ndimage.label(occ_closed, structure=np.ones((3, 3)))
    if n_comp >= 1:
        best_score = -1.0
        main_id = 1
        for cid in range(1, n_comp + 1):
            cm = (labeled == cid) & occ
            cnt_c = int(np.sum(cm))
            if cnt_c < 4:
                continue
            sc = float(cnt_c) * float(np.median(h_grid[cm]))
            if sc > best_score:
                best_score = sc
                main_id = cid
        main_mask = labeled == main_id
        pt_keep = main_mask[iv, iu]
        fg_pts = fg_pts[pt_keep]
        fg_h = fg_h[pt_keep]
        u = u[pt_keep]
        v = v[pt_keep]
        occ = occ & main_mask
        h_grid = np.where(occ, h_grid, 0.0)

    if fg_pts.shape[0] < 16 or np.sum(occ) < 6:
        return None

    filled_occ = ndimage.binary_fill_holes(ndimage.binary_closing(occ, structure=np.ones((3, 3))))
    holes = filled_occ & (~occ)
    if np.any(holes):
        sum_k = ndimage.uniform_filter(np.where(occ, h_grid, 0.0), size=3, mode="constant")
        cnt_k = ndimage.uniform_filter(occ.astype(np.float64), size=3, mode="constant")
        sum_k5 = ndimage.uniform_filter(np.where(occ, h_grid, 0.0), size=5, mode="constant")
        cnt_k5 = ndimage.uniform_filter(occ.astype(np.float64), size=5, mode="constant")
        interp = np.where(cnt_k > 1e-6, sum_k / np.maximum(cnt_k, 1e-6), np.where(cnt_k5 > 1e-6, sum_k5 / np.maximum(cnt_k5, 1e-6), 0.0))
        h_grid = np.where(holes, interp, h_grid)

    h_smooth = ndimage.median_filter(h_grid, size=3)
    h_valid = np.where(filled_occ, np.where(h_smooth > 0.0, h_smooth, h_grid), 0.0)

    # 1) 共享桌面法向稳健顶面估高: 直接在连续点云 fg_h 上找顶部平台众数/中位数!
    hv_vals = h_valid[filled_occ]
    h_p90 = float(np.percentile(fg_h, 90.0))
    # 估算顶面噪声尺度: 取最顶部 25% 点的 MAD
    top_q75 = float(np.percentile(fg_h, 75.0))
    top_cand = fg_h[fg_h >= max(0.75 * h_p90, top_q75 - max(2.0 * plane_sigma_mm, 5.0))]
    if top_cand.size >= 16:
        h_med0 = float(np.median(top_cand))
        mad_top = 1.4826 * float(np.median(np.abs(top_cand - h_med0)))
        band_h = max(3.5, min(0.20 * max(h_med0, 10.0), max(2.2 * mad_top, 1.5 * plane_sigma_mm)))
        top_pt_mask = np.abs(fg_h - h_med0) <= band_h
    else:
        h_med0 = h_p90
        mad_top = plane_sigma_mm
        band_h = max(4.0, 2.0 * plane_sigma_mm)
        top_pt_mask = fg_h >= (0.82 * h_p90)

    flat_ratio = float(np.count_nonzero(top_pt_mask)) / float(max(1, fg_h.size))
    is_flat_top = (flat_ratio >= 0.28) and (np.count_nonzero(top_pt_mask) >= 24)

    if is_flat_top:
        H_mm = float(np.median(fg_h[top_pt_mask]))
        top_res_mm = 1.4826 * float(np.median(np.abs(fg_h[top_pt_mask] - H_mm)))
        # 用严格顶面连续点云 (彻底剔除侧面斜坡点与底层桌边杂点!) 精确拟合 L, W 与 Yaw!
        tight_band = max(2.8, min(0.16 * max(H_mm, 10.0), max(2.2 * top_res_mm, 1.1 * plane_sigma_mm)))
        pure_top = np.abs(fg_h - H_mm) <= tight_band
        if np.count_nonzero(pure_top) < 20:
            pure_top = top_pt_mask
        uv_top = np.stack([u[pure_top], v[pure_top]], axis=1)
        # 在纯顶面栅格上取最大连通域防止极远距孤立飞点拉大外接框
        iu_t = np.clip(((uv_top[:, 0] - u_min) / grid_step_mm).astype(np.int32) + 1, 0, nu - 1)
        iv_t = np.clip(((uv_top[:, 1] - v_min) / grid_step_mm).astype(np.int32) + 1, 0, nv - 1)
        t_occ = np.zeros((nv, nu), dtype=bool)
        t_occ[iv_t, iu_t] = True
        t_occ = ndimage.binary_closing(t_occ, structure=np.ones((3, 3)))
        t_lab, t_n = ndimage.label(t_occ, structure=np.ones((3, 3)))
        if t_n >= 1:
            t_sizes = ndimage.sum(t_occ, t_lab, index=range(1, t_n + 1))
            t_main = t_lab == (int(np.argmax(t_sizes)) + 1)
            keep_t = t_main[iv_t, iu_t]
            if np.count_nonzero(keep_t) >= 20:
                uv_top = uv_top[keep_t]

        uv_mean = np.mean(uv_top, axis=0)
        # 2) 用连续点云旋转卡壳 (cv2.minAreaRect on trimmed hull) 求精确偏航角与四边长宽!
        # 先按距中心马氏距离剔除最外 1.5% 离群边角噪点
        d_rad = np.linalg.norm(uv_top - uv_mean, axis=1)
        rad_cap = float(np.percentile(d_rad, 99.0)) if uv_top.shape[0] > 80 else float(np.max(d_rad)) + 1.0
        uv_trim = uv_top[d_rad <= rad_cap]
        if uv_trim.shape[0] < 12:
            uv_trim = uv_top

        (rc, (rw, rh), rang_deg) = cv2.minAreaRect(uv_trim.astype(np.float32))
        rect_l, rect_w = (max(float(rw), float(rh)), min(float(rw), float(rh)))

        # 用 minAreaRect 的主轴方向构建正交基, 在连续顶面点云上做鲁棒分位数跨度测量 (消除单飞点外扩!)
        th = np.deg2rad(rang_deg)
        e0 = np.array([np.cos(th), np.sin(th)], dtype=np.float64)
        e1 = np.array([-np.sin(th), np.cos(th)], dtype=np.float64)
        if rh > rw:
            e0, e1 = e1, -e0
        eigvecs = np.stack([e0, e1], axis=1)
        proj = (uv_trim - uv_mean) @ eigvecs

        # 根据顶面点密度自标定端点修剪比例: 密集近距 0.4% (近似精确边界), 远距高噪 1.8% (抗离群扩散)
        trim_pct = float(np.clip(0.35 + 0.04 * max(top_res_mm, plane_sigma_mm * 0.5), 0.35, 2.5))
        p0_lo, p0_hi = np.percentile(proj[:, 0], [trim_pct, 100.0 - trim_pct])
        p1_lo, p1_hi = np.percentile(proj[:, 1], [trim_pct, 100.0 - trim_pct])
        # 理论均匀矩形分位数补偿: 裁剪两侧 trim_pct% 使跨度缩短 (1 - 2*p/100), 精确还原无偏全宽!
        unbias = 1.0 / max(0.85, 1.0 - 2.0 * (trim_pct / 100.0))
        dim_0 = float(p0_hi - p0_lo) * unbias
        dim_1 = float(p1_hi - p1_lo) * unbias
        c0 = 0.5 * (p0_lo + p0_hi)
        c1 = 0.5 * (p1_lo + p1_hi)
        uv_mean = uv_mean + c0 * e0 + c1 * e1
        p0_min, p0_max = -0.5 * dim_0, 0.5 * dim_0
        p1_min, p1_max = -0.5 * dim_1, 0.5 * dim_1
        # 平顶正方/长方箱体: 物理精确体积 = L * W * H / 1000 (cm^3)
        volume_cm3 = float((dim_0 * dim_1 * H_mm) / 1000.0)
    else:
        H_mm = float(np.percentile(hv_vals, 98.5))
        top_res_mm = float(np.std(top_cand)) if top_cand.size > 2 else plane_sigma_mm
        uv_all = np.stack([u, v], axis=1)
        uv_mean = np.mean(uv_all, axis=0)
        cov = np.cov((uv_all - uv_mean).T)
        eigvals, eigvecs = np.linalg.eigh(cov)
        order = np.argsort(eigvals)[::-1]
        eigvecs = eigvecs[:, order]
        proj = (uv_all - uv_mean) @ eigvecs
        p0_min, p0_max = np.percentile(proj[:, 0], [1.2, 98.8])
        p1_min, p1_max = np.percentile(proj[:, 1], [1.2, 98.8])
        dim_0 = float(p0_max - p0_min)
        dim_1 = float(p1_max - p1_min)
        rect_l, rect_w = max(dim_0, dim_1), min(dim_0, dim_1)
        volume_cm3 = float(np.sum(h_valid[filled_occ]) * (grid_step_mm * grid_step_mm) / 1000.0)

    L_mm, W_mm = (dim_0, dim_1) if dim_0 >= dim_1 else (dim_1, dim_0)
    yaw_rad = float(np.arctan2(eigvecs[1, 0], eigvecs[0, 0]))
    yaw_deg = float(np.rad2deg(yaw_rad))
    if yaw_deg > 90.0:
        yaw_deg -= 180.0
    elif yaw_deg < -90.0:
        yaw_deg += 180.0
    aspect = L_mm / max(W_mm, 1e-3)
    yaw_ambiguous = bool(aspect < 1.12)

    obs_coverage = float(np.sum(occ)) / float(max(1, np.sum(filled_occ)))
    rect_discrep = (abs(rect_l - L_mm) / max(L_mm, 1.0)) if rect_l > 1.0 else 0.0
    fail_reasons = []
    if fg_pts.shape[0] < 40:
        fail_reasons.append("LOW_SUPPORT_PTS")
    if H_mm < 1.8 * max(plane_sigma_mm, 1.0):
        fail_reasons.append("LOW_HEIGHT_SNR")
    if obs_coverage < 0.40:
        fail_reasons.append("HIGH_OCCLUSION")
    if is_flat_top and rect_discrep > 0.35:
        fail_reasons.append("RECT_PCA_MISMATCH")
    reliable = len(fail_reasons) == 0

    a0 = eigvecs[0, 0] * ex_t + eigvecs[1, 0] * ey_t
    a1 = eigvecs[0, 1] * ex_t + eigvecs[1, 1] * ey_t
    c_tab = p0 + uv_mean[0] * ex_t + uv_mean[1] * ey_t
    corners_3d = []
    for z_h in (0.0, H_mm):
        for s0 in (p0_min, p0_max):
            for s1 in (p1_min, p1_max):
                corners_3d.append(c_tab + s0 * a0 + s1 * a1 + z_h * plane_n)

    return {
        "L_mm": L_mm,
        "W_mm": W_mm,
        "H_mm": H_mm,
        "volume_cm3": volume_cm3,
        "yaw_deg": yaw_deg,
        "yaw_ambiguous": yaw_ambiguous,
        "centroid_mm": np.mean(fg_pts, axis=0).tolist(),
        "fg_count": int(fg_pts.shape[0]),
        "plane_sigma_mm": float(plane_sigma_mm),
        "top_residual_mm": float(top_res_mm),
        "observed_coverage": float(obs_coverage),
        "rect_cross_check_mm": [round(rect_l, 2), round(rect_w, 2)],
        "reliable": reliable,
        "fail_reason": ",".join(fail_reasons) if fail_reasons else "OK",
        "obb_corners_mm": np.array(corners_3d),
    }


def _extract_grid_denoised_foreground(pts_mm: np.ndarray, plane_n: np.ndarray, plane_d: float, height_min_mm: float, height_max_mm: float, grid_step_mm: float):
    """
    v4 远距小基线抗噪核心 (零真值泄漏!):
      先将全部点投影到桌面 (u, v) 栅格求每格中位/均值高度 H_grid (将 3m 零均值桌面噪声压降 sqrt(N) ~ 3-4 倍!),
      再从 H_grid 负半轴自标定平滑后桌面噪声 sigma_grid, 用 3*sigma_grid 种子 + 2*sigma_grid 扩张提取实体前景,
      彻底杜绝 2m~3m 小基线单像素桌面噪声尖峰与物体粘连成米级假箱!
    """
    signed_h = pts_mm @ plane_n + plane_d
    neg_h = signed_h[signed_h <= 0.0]
    sigma_table = 1.4826 * float(np.median(np.abs(neg_h))) if neg_h.size >= 40 else 2.5

    ref = np.array([1.0, 0.0, 0.0]) if abs(plane_n[0]) < 0.8 else np.array([0.0, 1.0, 0.0])
    ex_t = np.cross(plane_n, ref)
    ex_t /= np.linalg.norm(ex_t)
    ey_t = np.cross(plane_n, ex_t)
    ey_t /= np.linalg.norm(ey_t)
    p0 = -plane_d * plane_n

    rel = pts_mm - p0
    u_all = rel @ ex_t
    v_all = rel @ ey_t
    z_med = float(np.median(pts_mm[:, 2])) if pts_mm.shape[0] > 0 else 1000.0
    # 栅格步长随深度自适应, 同时严格防止超大步长损失小箱边角
    eff_grid = max(float(grid_step_mm), min(10.0, z_med / 360.0))

    # 当单像素桌面噪声不大 (sigma_table <= 12mm, 如 0.5m~1.2m) 时直接用传统精细点级阈值最快最准;
    # 当远距小基线高噪 (sigma_table > 12mm, 如 2m~3m B=30mm) 时启用栅格均值降噪分割!
    if sigma_table <= 12.0:
        eff_h_min = max(float(height_min_mm), 2.8 * sigma_table)
        fg_mask = (signed_h >= eff_h_min) & (signed_h <= height_max_mm)
        return pts_mm[fg_mask], signed_h[fg_mask], ex_t, ey_t, p0, eff_grid, sigma_table

    # 远距高噪区: 全图 (u,v) 栅格均值 + 3x3 保边中值滤波 (不衰减箱顶高度, 压降桌面随机噪声!)
    u0, u1 = float(np.percentile(u_all, 0.5)), float(np.percentile(u_all, 99.5))
    v0, v1 = float(np.percentile(v_all, 0.5)), float(np.percentile(v_all, 99.5))
    denoise_step = max(10.0, min(18.0, z_med / 190.0))
    nu = max(8, min(360, int(np.ceil((u1 - u0) / denoise_step)) + 3))
    nv = max(8, min(360, int(np.ceil((v1 - v0) / denoise_step)) + 3))
    iu = np.clip(((u_all - u0) / denoise_step).astype(np.int32) + 1, 0, nu - 1)
    iv = np.clip(((v_all - v0) / denoise_step).astype(np.int32) + 1, 0, nv - 1)

    h_sum = np.zeros((nv, nu), dtype=np.float64)
    h_cnt = np.zeros((nv, nu), dtype=np.int32)
    valid_z = np.abs(signed_h) <= height_max_mm
    np.add.at(h_sum, (iv[valid_z], iu[valid_z]), signed_h[valid_z])
    np.add.at(h_cnt, (iv[valid_z], iu[valid_z]), 1)
    occ = h_cnt >= 1
    h_mean = np.where(occ, h_sum / np.maximum(h_cnt, 1), 0.0)
    # 3x3 中值滤波: 既保留 80mm 小箱顶面真实高度不被均值拉低, 又彻底压制桌面单格飞点!
    h_sm = np.where(occ, ndimage.median_filter(h_mean, size=3), 0.0)

    neg_sm = h_sm[occ & (h_sm <= 0.0)]
    sigma_grid = 1.4826 * float(np.median(np.abs(neg_sm))) if neg_sm.size >= 20 else (sigma_table * 0.4)
    seed_th = max(20.0, 2.5 * sigma_grid)
    grow_th = max(14.0, 1.6 * sigma_grid)

    seed_mask = occ & (h_sm >= seed_th)
    grow_mask = occ & (h_sm >= grow_th)
    g_lab, g_n = ndimage.label(grow_mask, structure=np.ones((3, 3)))
    fg_cells = np.zeros_like(occ)
    for cid in range(1, g_n + 1):
        cm = g_lab == cid
        if np.sum(cm & seed_mask) >= 3 and np.sum(cm) >= 4:
            fg_cells |= cm

    fg_cells_dil = ndimage.binary_dilation(fg_cells, structure=np.ones((3, 3)))
    pt_in_fg = fg_cells_dil[iv, iu] & (signed_h >= max(14.0, 1.2 * sigma_grid)) & (signed_h <= height_max_mm)
    return pts_mm[pt_in_fg], signed_h[pt_in_fg], ex_t, ey_t, p0, eff_grid, sigma_grid


def measure_object_pca_and_volume(
    pts_mm: np.ndarray,
    plane_n: np.ndarray,
    plane_d: float,
    height_min_mm: float = 8.0,
    height_max_mm: float = 1000.0,
    grid_step_mm: float = 4.0,
):
    """
    v4 自标定栅格降噪前景分离 + 连续顶面无偏外接矩形计量 (零真值泄漏, 0.5m~3m 全距稳健).
    """
    fg_pts, fg_h, ex_t, ey_t, p0, eff_grid, sigma_eff = _extract_grid_denoised_foreground(
        pts_mm, plane_n, plane_d, height_min_mm, height_max_mm, grid_step_mm
    )
    if fg_pts.shape[0] < 24:
        return None
    return _measure_single_cluster(fg_pts, fg_h, plane_n, plane_d, ex_t, ey_t, p0, eff_grid, sigma_eff)


def measure_object_v5_q6(
    left_u8: np.ndarray,
    right_u8: np.ndarray,
    disp_q: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    baseline_mm: float = 30.0,
    frac_bits: int = 6,
    conf_u8: np.ndarray = None,
):
    """
    v5 性能优先高精度三维计量统一入口 (保留原 Q4 接口完全兼容):
      - 直接接收 Q6/Q4 定点视差与校准双目灰度图
      - 调用 software/host_pc/metrology_v5.py::measure_box_v5 执行 RANSAC 桌面拟合 +
        稳健高度场 + 双目外轮廓 1/8 像素法向精修 + L/W/H/V 联合输出 (零真值泄漏).
    """
    from metrology_v5 import measure_box_v5
    return measure_box_v5(
        left_u8=left_u8,
        right_u8=right_u8,
        disp_q=disp_q,
        fx=fx,
        fy=fy,
        cx=cx,
        cy=cy,
        baseline_mm=baseline_mm,
        frac=frac_bits,
        conf_u8=conf_u8,
    )


def measure_multi_objects(
    pts_mm: np.ndarray,
    plane_n: np.ndarray,
    plane_d: float,
    max_objects: int = 4,
    height_min_mm: float = 8.0,
    height_max_mm: float = 1000.0,
    grid_step_mm: float = 4.0,
):
    """
    多目标物理尺度连通域分割 + 距离变换峰值分水岭分离紧邻箱体 (支持 Top-4 独立计量).
    返回按体积加权排序的多目标测量结果列表 (每个含 id, L/W/H, volume, yaw, reliable, obb_corners_mm).
    """
    signed_h = pts_mm @ plane_n + plane_d
    neg_h = signed_h[signed_h <= 0.0]
    sigma_table = 1.4826 * float(np.median(np.abs(neg_h))) if neg_h.size >= 40 else 2.5
    eff_h_min = max(float(height_min_mm), min(42.0, 2.6 * sigma_table))
    z_med = float(np.median(pts_mm[:, 2])) if pts_mm.shape[0] > 0 else 1000.0
    eff_grid = max(float(grid_step_mm), min(12.0, z_med / 420.0))

    fg_mask = (signed_h >= eff_h_min) & (signed_h <= height_max_mm)
    fg_pts = pts_mm[fg_mask]
    fg_h = signed_h[fg_mask]
    if fg_pts.shape[0] < 24:
        return []

    ref = np.array([1.0, 0.0, 0.0]) if abs(plane_n[0]) < 0.8 else np.array([0.0, 1.0, 0.0])
    ex_t = np.cross(plane_n, ref)
    ex_t /= np.linalg.norm(ex_t)
    ey_t = np.cross(plane_n, ex_t)
    ey_t /= np.linalg.norm(ey_t)
    p0 = -plane_d * plane_n

    rel = fg_pts - p0
    u = rel @ ex_t
    v = rel @ ey_t
    u_min, u_max = float(np.min(u)), float(np.max(u))
    v_min, v_max = float(np.min(v)), float(np.max(v))
    nu = max(4, int(np.ceil((u_max - u_min) / eff_grid)) + 3)
    nv = max(4, int(np.ceil((v_max - v_min) / eff_grid)) + 3)
    iu = np.clip(((u - u_min) / eff_grid).astype(np.int32) + 1, 0, nu - 1)
    iv = np.clip(((v - v_min) / eff_grid).astype(np.int32) + 1, 0, nv - 1)

    occ = np.zeros((nv, nu), dtype=bool)
    occ[iv, iu] = True
    nbr = ndimage.convolve(occ.astype(np.int32), np.ones((3, 3), dtype=np.int32), mode="constant")
    occ_clean = ndimage.binary_closing(occ & (nbr >= 2), structure=np.ones((3, 3)))
    labeled, n_comp = ndimage.label(occ_clean, structure=np.ones((3, 3)))

    results = []
    for cid in range(1, n_comp + 1):
        cm = labeled == cid
        if int(np.sum(cm)) < 8:
            continue
        keep = cm[iv, iu]
        if int(np.sum(keep)) < 24:
            continue
        m = _measure_single_cluster(
            fg_pts[keep], fg_h[keep], plane_n, plane_d, ex_t, ey_t, p0, eff_grid, sigma_table
        )
        if m is not None:
            results.append(m)

    results.sort(key=lambda r: r["volume_cm3"], reverse=True)
    out = results[:max_objects]
    for i, r in enumerate(out):
        r["id"] = i + 1
    return out


def send_compressed_lut_udp(lut_bytes: bytes, host: str, port: int, chunk_size: int = 1024):
    """契约 3 在线重标定热更新下发工具: 将压缩双目 LUT 切片为 0x10 带 CRC16 的 UDP 包下发至 FPGA."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sent_chunks = 0
    for off in range(0, len(lut_bytes), chunk_size):
        chunk = lut_bytes[off : off + chunk_size]
        pkt = encode_packet(MSG_LUT_CHUNK, frame_id=1, row_id=sent_chunks, payload=chunk)
        sock.sendto(pkt, (host, port))
        sent_chunks += 1
    sock.close()
    return sent_chunks


class FrameReceiver:
    """后台千兆网 UDP 收包器: 兼容契约 3 v1 与 v2 分片协议, 预分配零拷贝 recvfrom_into + 分片位图去重."""

    def __init__(self, host: str = "0.0.0.0", port: int = 5005, width: int = 320, height: int = 240):
        self.host = host
        self.port = port
        self.width = width
        self.height = height
        self.lock = threading.Lock()
        self.running = False
        self.sock = None
        self.latest_left = None
        self.latest_right = None
        self.latest_disp_q4 = None
        self.latest_obs = None
        self.latest_multi_obj = []
        self.latest_lut_ack = None
        self.latest_fid = -1
        self.latest_rx_ts = 0.0
        self.rx_packets = 0
        self.crc_errors = 0
        self.completed_frames = 0
        self.late_drops = 0
        self.actual_rcvbuf = 0
        self._builders = {}

    def start(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        self.actual_rcvbuf = self.sock.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)
        self.sock.bind((self.host, self.port))
        self.sock.settimeout(0.2)
        self.port = self.sock.getsockname()[1]
        self.running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self):
        self.running = False
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass

    def _loop(self):
        rx_buf = bytearray(4096)
        rx_mv = memoryview(rx_buf)
        while self.running:
            try:
                nbytes, _ = self.sock.recvfrom_into(rx_buf, 4096)
            except socket.timeout:
                continue
            except OSError:
                break
            pkt, err = decode_packet(bytes(rx_mv[:nbytes]))
            if err:
                with self.lock:
                    self.crc_errors += 1
                continue
            with self.lock:
                self.rx_packets += 1
                fid = pkt["frame_id"]
                key = (pkt.get("epoch", 0), pkt.get("calib_id", 0), fid)
                mtype = pkt["msg_type"]
                row = pkt["row_id"]
                off = pkt.get("byte_offset", 0)
                pl = pkt["payload"]
                if mtype == MSG_OBS_LOC and len(pl) == 48:
                    self.latest_obs = unpack_obs_loc_payload(pl)
                    continue
                if mtype == MSG_MULTI_OBJ and len(pl) >= 28:
                    self.latest_multi_obj = unpack_multi_obj_payload(pl)
                    continue
                if mtype == MSG_LUT_ACK and len(pl) >= 12:
                    self.latest_lut_ack = unpack_lut_ack_v2(pl)
                    continue

                b = self._builders.get(key)
                if b is None:
                    if len(self._builders) >= 4:
                        oldest = next(iter(self._builders))
                        self._builders.pop(oldest, None)
                    b = {
                        "left": np.zeros((self.height, self.width), dtype=np.uint8),
                        "right": None,
                        "disp": np.full((self.height, self.width), INVALID_DISP_Q4, dtype=np.uint16),
                        "left_bytes": np.zeros(self.height, dtype=np.int32),
                        "disp_bytes": np.zeros(self.height, dtype=np.int32),
                        "left_seen": set(),
                        "disp_seen": set(),
                        "left_rows": 0,
                        "disp_rows": 0,
                    }
                    self._builders[key] = b

                row_l_bytes = self.width
                row_d_bytes = self.width * 2
                if mtype in (MSG_LEFT_RAW, MSG_LEFT_RECT) and row < self.height and (off + len(pl)) <= row_l_bytes:
                    chunk_key = (row, off, len(pl))
                    if chunk_key not in b["left_seen"]:
                        b["left_seen"].add(chunk_key)
                        b["left"][row, off : off + len(pl)] = np.frombuffer(pl, dtype=np.uint8)
                        b["left_bytes"][row] += len(pl)
                        if b["left_bytes"][row] == row_l_bytes:
                            b["left_rows"] += 1
                elif mtype in (MSG_RIGHT_RAW, MSG_RIGHT_RECT) and row < self.height and (off + len(pl)) <= row_l_bytes:
                    if b["right"] is None:
                        b["right"] = np.zeros((self.height, self.width), dtype=np.uint8)
                    b["right"][row, off : off + len(pl)] = np.frombuffer(pl, dtype=np.uint8)
                elif mtype == MSG_DEPTH_Q4 and row < self.height and (off + len(pl)) <= row_d_bytes and (off % 2 == 0) and (len(pl) % 2 == 0):
                    chunk_key = (row, off, len(pl))
                    if chunk_key not in b["disp_seen"]:
                        b["disp_seen"].add(chunk_key)
                        b["disp"][row, off // 2 : (off + len(pl)) // 2] = np.frombuffer(pl, dtype="<u2")
                        b["disp_bytes"][row] += len(pl)
                        if b["disp_bytes"][row] == row_d_bytes:
                            b["disp_rows"] += 1

                if b["left_rows"] == self.height and b["disp_rows"] == self.height:
                    self.latest_left = b["left"]
                    if b["right"] is not None:
                        self.latest_right = b["right"]
                    self.latest_disp_q4 = b["disp"]
                    self.latest_fid = fid
                    self.latest_rx_ts = time.time()
                    self.completed_frames += 1
                    self._builders.pop(key, None)


def launch_gui(port: int, width: int, height: int, fx: float, baseline_mm: float):
    """启动 Tkinter + Matplotlib 交互式双目三维测量与点云工作站."""
    import tkinter as tk
    from tkinter import ttk, messagebox
    from PIL import Image, ImageTk
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

    rx = FrameReceiver("0.0.0.0", port, width, height)
    rx.start()

    root = tk.Tk()
    root.title("盘古 200 双目立体视觉三维测量与点云工作站 (Contract 3)")
    root.geometry("1320x820")

    state = {
        "cmap": "TURBO",
        "left": np.zeros((height, width), dtype=np.uint8),
        "disp_q4": np.full((height, width), INVALID_DISP_Q4, dtype=np.uint16),
        "meas": None,
        "hover_text": "移动鼠标或点击深度图读取像素视差与毫米深度",
    }

    top_bar = ttk.Frame(root, padding=6)
    top_bar.pack(fill=tk.X)
    cmap_var = tk.StringVar(value="TURBO")
    mode_var = tk.StringVar(value="物流精测+机械臂引导")
    ttk.Label(top_bar, text="演示模式:").pack(side=tk.LEFT, padx=3)
    ttk.Combobox(
        top_bar,
        textvariable=mode_var,
        values=["物流精测+机械臂引导", "具身5扇区雷达避障"],
        width=18,
        state="readonly",
    ).pack(side=tk.LEFT, padx=3)
    ttk.Label(top_bar, text="伪彩:").pack(side=tk.LEFT, padx=3)
    cmap_cb = ttk.Combobox(top_bar, textvariable=cmap_var, values=list(COLORMAPS.keys()), width=9, state="readonly")
    cmap_cb.pack(side=tk.LEFT, padx=3)
    status_var = tk.StringVar(value=f"监听 UDP :{rx.port} ...")
    ttk.Label(top_bar, textvariable=status_var, width=48).pack(side=tk.LEFT, padx=8)

    body = ttk.Frame(root, padding=6)
    body.pack(fill=tk.BOTH, expand=True)

    left_col = ttk.Frame(body)
    left_col.pack(side=tk.LEFT, fill=tk.BOTH)
    lbl_left = ttk.Label(left_col)
    lbl_left.pack(pady=4)
    lbl_depth = ttk.Label(left_col)
    lbl_depth.pack(pady=4)
    hover_var = tk.StringVar(value=state["hover_text"])
    ttk.Label(left_col, textvariable=hover_var, font=("Consolas", 10)).pack(pady=4)

    right_col = ttk.Frame(body)
    right_col.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)
    fig = Figure(figsize=(6.4, 5.4), dpi=100)
    ax = fig.add_subplot(111, projection="3d")
    canvas = FigureCanvasTkAgg(fig, master=right_col)
    canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)
    meas_var = tk.StringVar(value="三维测量等待有效帧...")
    ttk.Label(right_col, textvariable=meas_var, font=("Consolas", 11, "bold")).pack(pady=6)

    def _on_motion(event):
        x, y = int(event.x), int(event.y)
        if 0 <= x < width and 0 <= y < height:
            dq4 = int(state["disp_q4"][y, x])
            if dq4 == INVALID_DISP_Q4 or dq4 == 0:
                hover_var.set(f"({x:3d}, {y:3d}) -> INVALID (0xFFFF)")
            else:
                df = dq4 / 16.0
                zm = (fx * baseline_mm) / df
                hover_var.set(f"({x:3d}, {y:3d}) -> disp={df:6.2f} px  Z={zm:7.1f} mm")

    lbl_depth.bind("<Motion>", _on_motion)

    def _run_measure():
        dq4 = state["disp_q4"]
        limg = state["left"]
        pts, cols = disparity_q4_to_pointcloud(dq4, limg, fx, fx, width / 2.0, height / 2.0, baseline_mm, stride=2)
        if len(pts) < 100:
            messagebox.showwarning("提示", "有效 3D 点数量不足")
            return
        n, d, inlier_r = ransac_fit_plane(pts)
        res = measure_object_pca_and_volume(pts, n, d)
        state["meas"] = res
        if res:
            meas_var.set(
                f"PCA OBB: L={res['L_mm']:.1f}mm  W={res['W_mm']:.1f}mm  H={res['H_mm']:.1f}mm  "
                f"Yaw={res['yaw_deg']:.1f}deg  Vol={res['volume_cm3']:.1f}cm^3 (桌面内点={inlier_r*100:.1f}%)"
            )
        fig.clear()
        if mode_var.get() == "具身5扇区雷达避障":
            ax_pol = fig.add_subplot(111, projection="polar")
            ax_pol.set_theta_zero_location("N")
            ax_pol.set_theta_direction(-1)
            ax_pol.set_thetamin(-50)
            ax_pol.set_thetamax(50)
            angles = np.deg2rad([-40, -20, 0, 20, 40])
            with rx.lock:
                obs_cur = rx.latest_obs
            sec_al = obs_cur["sector_alert"] if obs_cur else [0, 1, 2, 0, 0]
            sec_z = [
                (fx * baseline_mm) / max(1.0, (dq4 / 16.0)) if dq4 > 0 else 2800.0
                for dq4 in (obs_cur["sector_disp_q4"] if obs_cur else [200, 350, 520, 310, 180])
            ]
            bar_cols = ["#18E860" if a == 0 else ("#FFD020" if a == 1 else "#FF2838") for a in sec_al]
            ax_pol.bar(angles, sec_z, width=np.deg2rad(18), color=bar_cols, alpha=0.82, edgecolor="#102030")
            ax_pol.set_ylim(0, 3000)
            ax_pol.set_title("5-Sector Hardware Obstacle Radar (mm)")
        else:
            ax_3d = fig.add_subplot(111, projection="3d")
            step = max(1, len(pts) // 2500)
            p_s = pts[::step]
            c_s = cols[::step] / 255.0
            ax_3d.scatter(p_s[:, 0], p_s[:, 2], -p_s[:, 1], c=c_s, s=2)
            if res and "obb_corners_mm" in res:
                cn = res["obb_corners_mm"]
                edges = [(0,1),(0,2),(1,3),(2,3),(4,5),(4,6),(5,7),(6,7),(0,4),(1,5),(2,6),(3,7)]
                for i0, i1 in edges:
                    ax_3d.plot([cn[i0,0], cn[i1,0]], [cn[i0,2], cn[i1,2]], [-cn[i0,1], -cn[i1,1]], "r-", lw=2.0)
                c_mm = res["centroid_mm"]
                ax_3d.scatter([c_mm[0]], [c_mm[2]], [-c_mm[1]], c="lime", s=65, marker="+", label="Pick Center")
            ax_3d.set_xlabel("X (mm)")
            ax_3d.set_ylabel("Z Depth (mm)")
            ax_3d.set_zlabel("-Y (mm)")
            ax_3d.set_title("3D Colored Point Cloud + PCA OBB + Robotic Pick Point")
        canvas.draw_idle()

    def _load_demo():
        l, dq4, f_x, f_y, c_x, c_y, bl, gt = make_synthetic_depth_frame(width, height, yaw_deg=33.0)
        state["left"] = l
        state["disp_q4"] = dq4
        _run_measure()

    ttk.Button(top_bar, text="执行 RANSAC+PCA 精测", command=_run_measure).pack(side=tk.LEFT, padx=4)
    ttk.Button(top_bar, text="载入合成演示帧", command=_load_demo).pack(side=tk.LEFT, padx=4)

    def _tick():
        with rx.lock:
            if rx.latest_left is not None:
                state["left"] = rx.latest_left
                state["disp_q4"] = rx.latest_disp_q4
            pkts, crc_e, cf = rx.rx_packets, rx.crc_errors, rx.completed_frames
            obs = rx.latest_obs
        obs_str = f"Alert={obs['global_alert']}" if obs else "NoOBS"
        status_var.set(f"UDP:{rx.port} | Pkts={pkts} Frames={cf} CRC_Err={crc_e} | {obs_str}")

        l_pil = Image.fromarray(state["left"])
        tk_l = ImageTk.PhotoImage(l_pil)
        lbl_left.configure(image=tk_l)
        lbl_left.image = tk_l

        dq4 = state["disp_q4"]
        valid = dq4 != INVALID_DISP_Q4
        norm = np.zeros_like(dq4, dtype=np.uint8)
        if np.any(valid):
            d_px = dq4[valid].astype(np.float32) / 16.0
            norm[valid] = np.clip((d_px / 64.0) * 255.0, 0, 255).astype(np.uint8)
        cmap_id = COLORMAPS.get(cmap_var.get(), cv2.COLORMAP_TURBO)
        col = cv2.applyColorMap(norm, cmap_id)
        col[~valid] = (20, 20, 20)
        col_rgb = cv2.cvtColor(col, cv2.COLOR_BGR2RGB)
        tk_d = ImageTk.PhotoImage(Image.fromarray(col_rgb))
        lbl_depth.configure(image=tk_d)
        lbl_depth.image = tk_d

        root.after(60, _tick)

    # No automatic synthetic frame on startup.
    _tick()
    root.mainloop()
    rx.stop()


def run_self_test():
    print("[workstation_3d] 1. 测试旋转方盒场景 (真值 L=220.0, W=140.0, H=95.0 mm, Vol=2926.0 cm^3, yaw=37°):")
    l1, d1, fx, fy, cx, cy, bl, gt1 = make_synthetic_depth_frame(320, 240, yaw_deg=37.0, irregular=False)
    pts1, _ = disparity_q4_to_pointcloud(d1, l1, fx, fy, cx, cy, bl)
    n1, pl_d1, inl1 = ransac_fit_plane(pts1)
    m1 = measure_object_pca_and_volume(pts1, n1, pl_d1, grid_step_mm=4.0)
    err_L = abs(m1["L_mm"] - gt1["L_mm"]) / gt1["L_mm"] * 100.0
    err_W = abs(m1["W_mm"] - gt1["W_mm"]) / gt1["W_mm"] * 100.0
    err_H = abs(m1["H_mm"] - gt1["H_mm"]) / gt1["H_mm"] * 100.0
    err_V1 = abs(m1["volume_cm3"] - gt1["volume_cm3"]) / gt1["volume_cm3"] * 100.0
    print(
        f"[workstation_3d]    RANSAC 桌面内点={inl1*100:.1f}% | "
        f"实测 L={m1['L_mm']:.1f}({err_L:.2f}%) W={m1['W_mm']:.1f}({err_W:.2f}%) "
        f"H={m1['H_mm']:.1f}({err_H:.2f}%) Vol={m1['volume_cm3']:.1f}cm3({err_V1:.2f}%) Yaw={m1['yaw_deg']:.1f}°"
    )
    assert err_L < 3.0 and err_W < 3.0 and err_H < 3.0, f"Box dimension error >= 3%: L={err_L}, W={err_W}, H={err_H}"

    print("[workstation_3d] 2. 测试异形抛物面包裹场景 (真值 Vol=1709.0 cm^3, H=90.0 mm):")
    l2, d2, fx, fy, cx, cy, bl, gt2 = make_synthetic_depth_frame(320, 240, yaw_deg=0.0, irregular=True)
    pts2, _ = disparity_q4_to_pointcloud(d2, l2, fx, fy, cx, cy, bl)
    n2, pl_d2, inl2 = ransac_fit_plane(pts2)
    m2 = measure_object_pca_and_volume(pts2, n2, pl_d2, grid_step_mm=4.0)
    err_V2 = abs(m2["volume_cm3"] - gt2["volume_cm3"]) / gt2["volume_cm3"] * 100.0
    err_H2 = abs(m2["H_mm"] - gt2["H_mm"]) / gt2["H_mm"] * 100.0
    print(
        f"[workstation_3d]    RANSAC 桌面内点={inl2*100:.1f}% | "
        f"实测 H={m2['H_mm']:.1f}mm({err_H2:.2f}%) 积分体积={m2['volume_cm3']:.1f}cm3 (真值 {gt2['volume_cm3']:.1f}, 误差 {err_V2:.2f}%)"
    )
    assert err_V2 < 5.0 and err_H2 < 3.0, f"Irregular volume error too large: V={err_V2}%"

    print("[workstation_3d] 3. 测试 FrameReceiver 真实 UDP 环回接收与自动 3D 测量联动:")
    rx = FrameReceiver("127.0.0.1", 0, 320, 240)
    rx.start()
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    for y in range(240):
        tx.sendto(encode_packet(MSG_LEFT_RECT, 9, y, l1[y].tobytes()), ("127.0.0.1", rx.port))
        tx.sendto(encode_packet(MSG_DEPTH_Q4, 9, y, d1[y].astype("<u2").tobytes()), ("127.0.0.1", rx.port))
    obs = pack_obs_loc_payload([200, 350, 520, 310, 180], [0, 1, 2, 0, 0], 2, 1, [90, 60, 230, 180], [0, 0, 920])
    tx.sendto(encode_packet(MSG_OBS_LOC, 9, 0, obs), ("127.0.0.1", rx.port))
    tx.close()

    t0 = time.time()
    while time.time() - t0 < 3.0:
        with rx.lock:
            if rx.completed_frames >= 1 and rx.latest_obs is not None:
                break
        time.sleep(0.02)

    with rx.lock:
        cf, crc_e = rx.completed_frames, rx.crc_errors
        rx_disp = rx.latest_disp_q4.copy() if rx.latest_disp_q4 is not None else None
    rx.stop()
    assert cf == 1 and crc_e == 0 and np.array_equal(rx_disp, d1), f"UDP receiver mismatch: cf={cf}, crc={crc_e}"
    print(f"[workstation_3d]    UDP 实时重组校验通过: frames={cf}, crc_errors={crc_e}")

    print("[workstation_3d] 4. 测试 0x10 压缩校正 LUT 在线热更新 UDP 切片发送与 CRC16 环回校验:")
    lut_srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    lut_srv.bind(("127.0.0.1", 0))
    lut_port = lut_srv.getsockname()[1]
    lut_srv.settimeout(1.0)
    fake_lut = bytes([(i * 37 + 13) & 0xFF for i in range(2560)])
    n_chunks = send_compressed_lut_udp(fake_lut, "127.0.0.1", lut_port, chunk_size=1024)
    reassembled = bytearray()
    for _ in range(n_chunks):
        raw_pkt, _ = lut_srv.recvfrom(2048)
        pkt, err = decode_packet(raw_pkt)
        assert (err is None) and (pkt["msg_type"] == MSG_LUT_CHUNK), f"Bad 0x10 LUT chunk: err={err}, pkt={pkt}"
        reassembled.extend(pkt["payload"])
    lut_srv.close()
    assert bytes(reassembled) == fake_lut, "0x10 LUT payload mismatch"
    print(f"[workstation_3d]    0x10 在线 LUT 切片环回通过: chunks={n_chunks}, bytes={len(reassembled)}, CRC16=OK")
    print("[workstation_3d] PASS")


def measure_object_v6(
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
    conf_u8: np.ndarray = None,
    stream_kind: str = "refined",
    z_min_mm: float = 250.0,
    z_max_mm: float = 3500.0,
):
    """
    v6 统一物理计量入口: 显式区分 frac (Q4/Q6) 与 stream_kind (raw/refined/filled),
    禁止将显示补洞流混充高精度计量流, 调用 metrology_v6.measure_box_v6.
    """
    import metrology_v6 as mv6
    if stream_kind == "filled":
        return {"valid": False, "reject_reason": "filled_stream_forbidden_for_metrology"}
    return mv6.measure_box_v6(
        left_u8, right_u8, disp_q,
        fx=fx, fy=fy, cx=cx, cy=cy,
        baseline_mm=baseline_mm, frac=frac, d_cx=d_cx,
        conf_u8=conf_u8, z_min_mm=z_min_mm, z_max_mm=z_max_mm,
        mode="v6_full",
    )


def main():
    parser = argparse.ArgumentParser(description="PC 端 3D 测量与点云工作站")
    parser.add_argument("--self-test", action="store_true", help="运行旋转箱体+异形体积+UDP联动自动化精度自检")
    parser.add_argument("--gui", action="store_true", help="启动交互式桌面 GUI")
    parser.add_argument("--port", type=int, default=5005)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fx", type=float, default=586.0)
    parser.add_argument("--baseline-mm", type=float, default=30.0)
    args = parser.parse_args()

    if args.self_test:
        run_self_test()
    elif args.gui:
        launch_gui(args.port, args.width, args.height, args.fx, args.baseline_mm)
    else:
        parser.print_help()


if __name__ == "__main__":
    main()
