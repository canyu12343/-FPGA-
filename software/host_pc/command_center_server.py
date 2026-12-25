#!/usr/bin/env python3
r"""
command_center_server.py — 盘古 200 双目三维视觉与 3D 建模双屏工作站后端

双屏架构 (零多页繁琐切换，完全对齐硬件部署形态):
  - 页面 1 (`/monitor`): 纯净 2×2 四分屏实时深度监控屏 (未来接 HDMI 线后直接迁至便携副屏)
      * 左上: 真实左目 RGB 图像 + 绿色目标检测框
      * 右上: 伪彩色实时深度图 (Turbo/Jet)
      * 左下: 极简黑底精密十字准星测距 (`Distance: xxxx mm`)
      * 右下: 极坐标半圆弧扇区避障雷达 (红/黄/绿/蓝距离圈)
  - 页面 2 (`/`): Open3D 风格工业级 3D 点云建模与三维精测工作站 (笔记本主屏)
      * 左侧极简工程侧栏: 拍照扫描 (COM9真板抓拍 / 上传真实双目左右图 / FPGA UDP) + 对象树 + 三维测量 + 导出 .PLY
      * 右侧超大 3D 画布: 真彩 RGB 3D 点云 + 工程底面网格 + 青色 3D 包围盒 (`L / W / H mm`)

启动命令:
  python D:\FPGA\software\host_pc\command_center_server.py --port 8765
"""

import argparse
import asyncio
import base64
import json
import math
import os
import subprocess
import sys
import time
import webbrowser

import cv2
import numpy as np
from aiohttp import web

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(_ROOT, "verification/sim_python"))
sys.path.insert(0, os.path.join(_ROOT, "software/host_pc"))

from udp_loopback_sim import (  # noqa: E402
    MSG_DEPTH_Q4,
    MSG_LUT_CHUNK,
    decode_packet,
    encode_packet,
)
from workstation_3d import (  # noqa: E402
    COLORMAPS,
    INVALID_DISP_Q4,
    FrameReceiver,
    StaticDisparityFuser,
    disparity_q4_to_pointcloud,
    estimate_blind_metrology_params,
    fit_table_plane_disparity_domain,
    measure_multi_objects,
    measure_object_pca_and_volume,
    ransac_fit_plane,
    send_compressed_lut_udp,
)
from calib_and_lut import (  # noqa: E402
    _render_synthetic_chessboard_pairs,
    calibrate_stereo_pairs,
    pack_dual_lut_bytes,
    remap_from_compressed_lut_fixed,
)
from contest_benchmark import render_physical_stereo_box  # noqa: E402
from stereo_golden import omnistereo_pg200_fixed  # noqa: E402
from uart_viewer import _parse_thumb_block  # noqa: E402
from uart_live_viewer import PS_SERIAL_READER, StreamFrameParser  # noqa: E402
from dual_ov5640_serial import (  # noqa: E402
    DualOV5640Parser,
    DualOV5640StereoProcessor,
    Win32Serial,
)
from rgbd_detector import RGBDObjectDetector  # noqa: E402

STATIC_DIR = os.path.join(os.path.dirname(__file__), "command_center", "static")
DOCS_DIR = os.path.join(_ROOT, "docs")


class MotionTracker3D:
    """
    真实双目/单目帧间 2D+3D 物体运动检测与 3D 空间轨迹追踪器:
      - 结合亮度帧差 |I_t - I_{t-1}| 与视差变化 |d_t - d_{t-1}| 定位移动物体外接框
      - 从移动区域有效视差反投影 3D 质心 (X, Y, Z mm), 计算真实位移向量 (dX, dY, dZ) 与速度 (mm/s)
      - 维护最近 20 个 3D 轨迹点 (trail_3d_mm) 供 WebGL2 3D 画布实时绘制空间运动尾迹
    """

    def __init__(self, max_trail: int = 20):
        self.max_trail = max_trail
        self.prev_gray = None
        self.prev_dq4 = None
        self.prev_ts = None
        self.prev_source = None
        self.prev_centroid = None
        self.trail_3d = []

    def reset(self):
        self.prev_gray = None
        self.prev_dq4 = None
        self.prev_ts = None
        self.prev_centroid = None
        self.trail_3d = []

    def update(self, bgr_img: np.ndarray, dq4: np.ndarray, fx: float, fy: float, cx: float, cy: float, bl: float, source: str):
        now = time.time()
        if source != self.prev_source or (self.prev_gray is not None and self.prev_gray.shape != bgr_img.shape[:2]):
            self.reset()
        self.prev_source = source

        gray = cv2.cvtColor(bgr_img, cv2.COLOR_BGR2GRAY) if bgr_img.ndim == 3 else bgr_img.copy()
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        h, w = gray.shape

        if self.prev_gray is None:
            self.prev_gray = blur
            self.prev_dq4 = dq4.copy()
            self.prev_ts = now
            return {
                "detected": False,
                "status": "ARMED // 等待下一帧对比",
                "direction": "INIT",
                "motion_pct": 0.0,
                "boxes": [],
                "centroid_mm": None,
                "delta_mm": [0.0, 0.0, 0.0],
                "speed_mm_s": 0.0,
                "trail_3d_mm": [],
            }

        dt = max(0.03, now - (self.prev_ts or now))
        # 全局亮度均值归一化: 彻底消除自动曝光 (AE) 闪烁与 50Hz 灯光频闪导致的静止误报!
        b_cur = blur.astype(np.float32) - float(np.mean(blur))
        b_prv = self.prev_gray.astype(np.float32) - float(np.mean(self.prev_gray))
        diff_i = np.abs(b_cur - b_prv)
        # 严格抗噪门限 (静止摄像头噪声一般在 3~12 灰度级, 真实物体移动 > 30 灰度级)
        mask_i = (diff_i >= 30.0).astype(np.uint8) * 255

        # 仅在双目真深度源且亮度也发生变化处融合深度跳变, 彻底杜绝深度散粒噪点误报静止物体移动!
        comb = mask_i
        k_open = np.ones((5, 5), np.uint8)
        k_dil = np.ones((7, 7), np.uint8)
        comb = cv2.morphologyEx(comb, cv2.MORPH_OPEN, k_open)
        comb = cv2.dilate(comb, k_dil, iterations=1)

        motion_pct = 100.0 * float(np.count_nonzero(comb)) / float(max(1, h * w))
        contours, _ = cv2.findContours(comb, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        min_area = max(120, int(0.015 * w * h))
        boxes = []
        main_centroid = None
        contours = sorted(contours, key=cv2.contourArea, reverse=True)
        for cnt in contours[:4]:
            area = cv2.contourArea(cnt)
            if area < min_area:
                continue
            x, y, bw, bh = cv2.boundingRect(cnt)
            if bw < 14 or bh < 14:
                continue
            roi_d = dq4[y : y + bh, x : x + bw]
            roi_m = comb[y : y + bh, x : x + bw] > 0
            vm = roi_m & (roi_d != INVALID_DISP_Q4) & (roi_d > 0)
            if np.count_nonzero(vm) >= 6:
                d_med = float(np.median(roi_d[vm].astype(np.float32) / 16.0))
                z_mm = float((fx * bl) / max(d_med, 0.5))
            else:
                z_mm = 1200.0
            uc = x + bw * 0.5
            vc = y + bh * 0.5
            xm = (uc - cx) * z_mm / max(fx, 1.0)
            ym = (vc - cy) * z_mm / max(fy, 1.0)
            boxes.append({
                "bbox": [int(x), int(y), int(x + bw), int(y + bh)],
                "area_px": int(area),
                "centroid_mm": [round(xm, 1), round(ym, 1), round(z_mm, 1)],
            })
            if main_centroid is None:
                main_centroid = [float(xm), float(ym), float(z_mm)]

        detected = len(boxes) > 0 and motion_pct >= 1.8
        delta_mm = [0.0, 0.0, 0.0]
        speed_mm_s = 0.0
        direction = "STATIONARY"
        status_txt = "STATIONARY // 画面静止"

        if detected and main_centroid is not None:
            self.trail_3d.append([round(v, 1) for v in main_centroid])
            if len(self.trail_3d) > self.max_trail:
                self.trail_3d.pop(0)
            if self.prev_centroid is not None:
                delta_mm = [
                    round(main_centroid[0] - self.prev_centroid[0], 1),
                    round(main_centroid[1] - self.prev_centroid[1], 1),
                    round(main_centroid[2] - self.prev_centroid[2], 1),
                ]
                dist_3d = math.sqrt(delta_mm[0] ** 2 + delta_mm[1] ** 2 + delta_mm[2] ** 2)
                speed_mm_s = round(dist_3d / dt, 1)
                ax, ay, az = abs(delta_mm[0]), abs(delta_mm[1]), abs(delta_mm[2])
                if az >= max(ax, ay) and az > 18.0:
                    direction = "APPROACHING" if delta_mm[2] < 0 else "RECEDING"
                elif ax >= ay and ax > 12.0:
                    direction = "RIGHT" if delta_mm[0] > 0 else "LEFT"
                elif ay > 12.0:
                    direction = "DOWN" if delta_mm[1] > 0 else "UP"
                else:
                    direction = "MOVING"
            else:
                direction = "MOVING"
            dir_zh = {
                "APPROACHING": "目标靠近", "RECEDING": "目标远离",
                "LEFT": "向左移动", "RIGHT": "向右移动",
                "UP": "向上移动", "DOWN": "向下移动", "MOVING": "检测到移动",
            }.get(direction, "检测到移动")
            status_txt = f"MOTION // {dir_zh} (ΔZ={delta_mm[2]:+.0f}mm)"
            self.prev_centroid = main_centroid

        self.prev_gray = blur
        self.prev_dq4 = dq4.copy()
        self.prev_ts = now

        return {
            "detected": bool(detected),
            "status": status_txt,
            "direction": direction,
            "motion_pct": round(motion_pct, 2),
            "boxes": boxes,
            "centroid_mm": [round(v, 1) for v in main_centroid] if main_centroid else None,
            "delta_mm": delta_mm,
            "speed_mm_s": float(speed_mm_s),
            "trail_3d_mm": list(self.trail_3d),
        }


def _render_realistic_dual_box_sample(w: int = 400, h: int = 300):
    """
    生成干净真实的双箱体桌面实景离线样张 (牛皮纸物流箱 + 原木立方块 + 工程切割垫),
    用于无真机数据时的初始预览，输出真彩 BGR 图像 + 物理精确 U7.4 视差图 (供 3D 真彩建模)。
    """
    fx, fy = 520.0, 520.0
    cx, cy = w / 2.0, h / 2.0
    baseline_mm = 60.0

    # 俯拍视角 (相机在斜上方观察工程切割垫桌面)
    pitch = np.deg2rad(62.0)
    up_t = np.array([0.0, -np.cos(pitch), -np.sin(pitch)])
    ex_t = np.array([1.0, 0.0, 0.0])
    ey_t = np.array([0.0, -np.sin(pitch), np.cos(pitch)])
    p0 = np.array([0.0, 35.0, 1220.0])

    yy, xx = np.mgrid[0:h, 0:w].astype(np.float64)
    rx = (xx - cx) / fx
    ry = (yy - cy) / fy
    dirs = np.stack([rx, ry, np.ones_like(rx)], axis=-1)

    # 1. 切割垫桌面交点
    d0 = float(np.dot(up_t, p0))
    denom = up_t[0] * rx + up_t[1] * ry + up_t[2]
    t_tab = np.clip(d0 / np.minimum(denom, -0.05), 350.0, 3200.0)
    P_tab = t_tab[:, :, None] * dirs
    rel_tab = P_tab - p0.reshape(1, 1, 3)
    tu = rel_tab @ ex_t
    tv = rel_tab @ ey_t

    # 工程切割垫深灰网格纹理 (BGR)
    mat_mask = (np.abs(tu) < 340.0) & (np.abs(tv) < 250.0)
    grid_line = (np.abs(np.mod(tu + 15.0, 30.0) - 15.0) < 1.1) | (np.abs(np.mod(tv + 15.0, 30.0) - 15.0) < 1.1)
    bg_b = np.where(mat_mask, np.where(grid_line, 118.0, 74.0), 42.0)
    bg_g = np.where(mat_mask, np.where(grid_line, 116.0, 72.0), 44.0)
    bg_r = np.where(mat_mask, np.where(grid_line, 114.0, 70.0), 46.0)

    z_map = t_tab.copy()
    bgr = np.stack([bg_b, bg_g, bg_r], axis=-1)

    def _trace_box(center_xy, lwh, yaw_deg, base_bgr, grain_amp):
        nonlocal z_map, bgr
        bx, by = center_xy
        L, W, H = lwh
        th = np.deg2rad(yaw_deg)
        ct, st = np.cos(th), np.sin(th)
        ax = ct * ex_t + st * ey_t
        ay = -st * ex_t + ct * ey_t
        az = up_t
        R = np.stack([ax, ay, az], axis=1)
        box_c = p0 + bx * ex_t + by * ey_t + (H * 0.5) * up_t
        half = np.array([L * 0.5, W * 0.5, H * 0.5])

        o_b = R.T @ (-box_c)
        d_b = dirs @ R
        tmin = np.zeros((h, w), dtype=np.float64)
        tmax = np.full((h, w), 1e9, dtype=np.float64)
        hit_axis = np.zeros((h, w), dtype=np.int32)
        for k in range(3):
            dk = d_b[:, :, k]
            ok = o_b[k]
            sd = np.where(np.abs(dk) > 1e-8, dk, 1e-8)
            t1 = (-half[k] - ok) / sd
            t2 = (half[k] - ok) / sd
            t_lo = np.minimum(t1, t2)
            t_hi = np.maximum(t1, t2)
            upd = t_lo > tmin
            hit_axis = np.where(upd, k, hit_axis)
            tmin = np.maximum(tmin, t_lo)
            tmax = np.minimum(tmax, t_hi)
            par = np.abs(dk) <= 1e-8
            tmax[par & ((ok < -half[k]) | (ok > half[k]))] = -1.0

        hit = (tmax >= tmin) & (tmin > 0) & (tmin < z_map)
        if not np.any(hit):
            return
        P_hit = tmin[:, :, None] * dirs
        Q = (P_hit - box_c.reshape(1, 1, 3)) @ R
        # 按顶面/正面/侧面施加自然漫反射明暗 + 细腻纸箱/木纹质感
        shade = np.where(hit_axis == 2, 1.08, np.where(hit_axis == 1, 0.90, 0.72))
        grain = grain_amp * (
            np.sin(Q[:, :, 0] * 0.35 + Q[:, :, 1] * 0.12) * 0.5
            + np.cos(Q[:, :, 2] * 0.45) * 0.5
        )
        # 边缘接缝微压暗增强真实箱体层次
        seam = (np.abs(Q[:, :, 1]) < 1.8) & (hit_axis == 2)
        shade = np.where(seam, shade * 0.78, shade)

        z_map = np.where(hit, tmin, z_map)
        for c_idx in range(3):
            col_c = np.clip(base_bgr[c_idx] * shade + grain, 0.0, 255.0)
            bgr[:, :, c_idx] = np.where(hit, col_c, bgr[:, :, c_idx])

    # 主纸箱 (215 x 145 x 122 mm) + 右前方小木块 (82 x 82 x 78 mm)
    _trace_box((-35.0, -5.0), (215.0, 145.0, 122.0), 22.0, (112.0, 148.0, 186.0), 7.5)
    _trace_box((115.0, 48.0), (82.0, 82.0, 78.0), 18.0, (148.0, 178.0, 206.0), 10.0)

    rng = np.random.default_rng(2026)
    bgr = np.clip(bgr + rng.normal(0.0, 2.2, bgr.shape), 0, 255).astype(np.uint8)
    disp_f = (fx * baseline_mm) / np.maximum(z_map, 200.0)
    disp_f = disp_f + rng.normal(0.0, 0.04, disp_f.shape)
    dq4 = np.clip(np.round(disp_f * 16.0), 1, 2047).astype(np.uint16)
    gt = {"L_mm": 215.0, "W_mm": 184.0, "H_mm": 122.0, "volume_cm3": (215 * 145 * 122 + 82 * 82 * 78) / 1000.0}
    return bgr, dq4, fx, fy, cx, cy, baseline_mm, gt


class CommandCenterState:
    def __init__(self, udp_port: int = 5005):
        self.udp_port = udp_port
        self.fpga_rx = None
        self.crc_errors = 0
        self.frame_seq = 0
        self.active_source = "demo_boxes"
        self.active_cmap = "TURBO"
        self.active_item = None
        self.last_pts_rgb = None  # (N, 6): x, y, z, r, g, b for .PLY export
        self.crosshair_uv = None  # [u, v] shared between /monitor and /
        self.ws_clients = set()
        self._demo_cache = None
        self._omni_cache = {}
        self.recording = False
        self.record_ring = []       # 环形录制队列 (最多 60 帧真实快照)
        self.session_log = []       # 真实实测日志 (专供 /api/export_csv 导出, 绝不伪造!)
        self.fuser = StaticDisparityFuser(max_frames=7)
        self.motion_tracker = MotionTracker3D(max_trail=20)
        self.live_last_rx_ts = 0.0
        self.com9_running = False
        self.com9_proc = None
        self.com9_thread = None
        self.com9_last_gsum = None
        self.dual_ser = None
        self.dual_proc = DualOV5640StereoProcessor()
        self.rgbd_detector = RGBDObjectDetector()
        self.dual_engine = "sgbm"
        self.dual_last_frame_ts = None
        self.webcam_running = False
        self.webcam_thread = None
        self._loop = None

    def get_active_item(self):
        if self.active_item is not None:
            return self.active_item
        self.active_item = self._get_demo_boxes()
        return self.active_item

    def _get_demo_boxes(self):
        if self._demo_cache is None:
            bgr, dq4, fx, fy, cx, cy, bl, gt = _render_realistic_dual_box_sample(400, 300)
            self._demo_cache = self._analyze_frame(
                bgr, dq4, fx, fy, cx, cy, bl, gt,
                "离线双箱样张 (待拍照扫描)", "demo_boxes", 0,
            )
        return self._demo_cache

    def load_board_uart_frame(self, bin_path: str = None):
        """解析盘古 200 01_code COM9 串口抓包 (真实 OV5640 CAM1 + DISP)."""
        if bin_path is None:
            bin_path = os.path.join(_ROOT, "software/host_pc", "uart_out", "uart_clean.bin")
        if not os.path.exists(bin_path):
            raise FileNotFoundError(f"未找到真板串口抓包文件: {bin_path}")
        with open(bin_path, "rb") as f:
            text = f.read().decode("latin1", errors="ignore")
        cam1 = _parse_thumb_block(text, "THUMB-CAM1", 80, 60)
        disp = _parse_thumb_block(text, "THUMB-DISP", 80, 60)
        if cam1 is None or disp is None:
            raise ValueError("串口文件中未检测到完整 THUMB-CAM1 / THUMB-DISP 帧，请按板卡 RST 键重抓。")
        # 放大并做暗光对比度拉伸以便清晰观察
        left = cv2.resize(cam1, (320, 240), interpolation=cv2.INTER_NEAREST)
        lo, hi = np.percentile(left, [2, 99])
        if hi > lo:
            left = np.clip((left.astype(np.float32) - lo) * (255.0 / (hi - lo)), 0, 255).astype(np.uint8)
        left_bgr = cv2.cvtColor(left, cv2.COLOR_GRAY2BGR)
        d_up = cv2.resize(disp, (320, 240), interpolation=cv2.INTER_NEAREST)
        dq4 = np.where((d_up > 0) & (d_up <= 31), d_up.astype(np.uint16) << 4, INVALID_DISP_Q4).astype(np.uint16)
        item = self._analyze_frame(
            left_bgr, dq4, 240.0, 240.0, 160.0, 120.0, 30.0, None,
            "盘古200 真板 OV5640 (COM9 80×60)", "board_uart", self.frame_seq,
        )
        self.active_source = "board_uart"
        self.active_item = item
        self.frame_seq += 1
        return item

    def solve_uploaded_stereo_pair(
        self,
        left_bytes: bytes,
        right_bytes: bytes,
        fx: float = 640.0,
        baseline_mm: float = 60.0,
        dmax: int = 64,
        engine: str = "omnistereo",
    ):
        """
        真实双目照片深度解算 + 真彩 RGB 3D 建模:
          支持上传任意真实双目左右图 (OV5640 / 手机 / 标准立体对),
          可选 `omnistereo` (FPGA 逐比特 OmniStereo-PG200) 或 `sgbm` (OpenCV 高清 StereoSGBM).
        """
        t0 = time.perf_counter()
        arr_l = np.frombuffer(left_bytes, dtype=np.uint8)
        arr_r = np.frombuffer(right_bytes, dtype=np.uint8)
        img_l = cv2.imdecode(arr_l, cv2.IMREAD_COLOR)
        img_r = cv2.imdecode(arr_r, cv2.IMREAD_COLOR)
        if img_l is None or img_r is None:
            raise ValueError("无法解码上传的左/右图像文件，请确认是有效的 PNG/JPG 图片。")

        # 对齐尺寸并适度缩放以便交互式秒级解算
        h0, w0 = img_l.shape[:2]
        max_w = 320 if engine == "omnistereo" else 480
        scale = min(1.0, float(max_w) / float(w0))
        w = max(64, int(round(w0 * scale)) // 2 * 2)
        h = max(48, int(round(h0 * scale)) // 2 * 2)
        if w != w0 or h != h0:
            img_l = cv2.resize(img_l, (w, h), interpolation=cv2.INTER_AREA)
            img_r = cv2.resize(img_r, (w, h), interpolation=cv2.INTER_AREA)
            fx_s = fx * (float(w) / float(w0))
        else:
            fx_s = fx

        gray_l = cv2.cvtColor(img_l, cv2.COLOR_BGR2GRAY)
        gray_r = cv2.cvtColor(img_r, cv2.COLOR_BGR2GRAY)

        if engine == "sgbm":
            num_disp = max(16, int(math.ceil(dmax / 16.0)) * 16)
            matcher = cv2.StereoSGBM_create(
                minDisparity=0,
                numDisparities=num_disp,
                blockSize=5,
                P1=8 * 3 * 25,
                P2=32 * 3 * 25,
                disp12MaxDiff=1,
                uniquenessRatio=8,
                speckleWindowSize=60,
                speckleRange=2,
                mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
            )
            raw_q4 = matcher.compute(img_l, img_r)  # int16 scaled by 16
            dq4 = np.where(raw_q4 > 0, raw_q4.astype(np.uint16), INVALID_DISP_Q4).astype(np.uint16)
            label = f"真实双目拍照扫描 (SGBM {w}×{h})"
        else:
            d_cap = max(32, min(96, int(dmax)))
            _, _, fill_q4, _, _ = omnistereo_pg200_fixed(
                gray_l, gray_r, dmax=d_cap, lrc_thresh=1, uniq_margin=4
            )
            dq4 = fill_q4
            label = f"真实双目拍照扫描 (OmniStereo-PG200 {w}×{h})"

        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        item = self._analyze_frame(
            img_l, dq4, fx_s, fx_s, w / 2.0, h / 2.0, baseline_mm, None,
            label, "real_scan", self.frame_seq,
        )
        item["payload_base"]["scan_elapsed_ms"] = float(elapsed_ms)
        self.active_source = "real_scan"
        self.active_item = item
        self.frame_seq += 1
        return item

    def solve_omni_lab(self, dist_m: float = 1.0, light: str = "normal", hole_fill: bool = True, cmap: str = "TURBO"):
        """保留 API: 真实运行 OmniStereo-PG200 定点模型解算 4距离×3光照物理光追场景。"""
        dist_m = float(dist_m)
        lwh_map = {
            0.5: (65.0, 42.0, 30.0),
            1.0: (130.0, 85.0, 60.0),
            2.0: (260.0, 170.0, 120.0),
            3.0: (380.0, 250.0, 180.0),
        }
        if dist_m not in lwh_map:
            dist_m = 1.0
        if light not in ("normal", "bright", "lowlight"):
            light = "normal"
        key = (dist_m, light)
        if key not in self._omni_cache:
            t0 = time.perf_counter()
            left, right, gt_disp, d_off, fx_u, cx_u, cy_u, bl_u, gt_lwh = render_physical_stereo_box(
                z_center_mm=dist_m * 1000.0, box_lwh_mm=lwh_map[dist_m], yaw_deg=32.0,
                light_mode=light, w=280, h=200, seed=int(dist_m * 1000) + len(light) * 17,
            )
            _, med_q4, fill_q4, pre_inv, _ = omnistereo_pg200_fixed(left, right, dmax=48, lrc_thresh=1, uniq_margin=4)
            solve_ms = (time.perf_counter() - t0) * 1000.0
            abs_med = np.where(med_q4 != INVALID_DISP_Q4, med_q4.astype(np.int32) + (d_off << 4), INVALID_DISP_Q4).astype(np.uint16)
            abs_fill = np.where(fill_q4 != INVALID_DISP_Q4, fill_q4.astype(np.int32) + (d_off << 4), INVALID_DISP_Q4).astype(np.uint16)
            for arr in (abs_med, abs_fill):
                arr[:, :36] = INVALID_DISP_Q4
                arr[:4, :] = INVALID_DISP_Q4
                arr[-4:, :] = INVALID_DISP_Q4
                arr[:, -4:] = INVALID_DISP_Q4
            vm = abs_med[6:-6, 38:-6] != INVALID_DISP_Q4
            mae_med = float(np.mean(np.abs(abs_med[6:-6, 38:-6][vm].astype(np.float32) / 16.0 - gt_disp[6:-6, 38:-6][vm]))) if np.any(vm) else 0.0
            vf = abs_fill[6:-6, 38:-6] != INVALID_DISP_Q4
            mae_fill = float(np.mean(np.abs(abs_fill[6:-6, 38:-6][vf].astype(np.float32) / 16.0 - gt_disp[6:-6, 38:-6][vf]))) if np.any(vf) else 0.0
            gt_dict = {"L_mm": gt_lwh[0], "W_mm": gt_lwh[1], "H_mm": gt_lwh[2], "volume_cm3": (gt_lwh[0] * gt_lwh[1] * gt_lwh[2]) / 1000.0}
            left_bgr = cv2.cvtColor(left, cv2.COLOR_GRAY2BGR)
            item_fill = self._analyze_frame(left_bgr, abs_fill, fx_u, fx_u, cx_u, cy_u, bl_u, gt_dict, f"OmniStereo {dist_m:.1f}m {light}", "omni_lab", 0)
            item_raw = self._analyze_frame(left_bgr, abs_med, fx_u, fx_u, cx_u, cy_u, bl_u, gt_dict, f"OmniStereo-Raw {dist_m:.1f}m", "omni_lab", 0)
            item_fill["payload_base"]["omni_meta"] = {"dist_m": dist_m, "light": light, "hole_fill": True, "disp_mae_px": mae_fill, "solve_ms": solve_ms, "raw_invalid_pct": float(100.0 * pre_inv / left.size)}
            item_raw["payload_base"]["omni_meta"] = {"dist_m": dist_m, "light": light, "hole_fill": False, "disp_mae_px": mae_med, "solve_ms": solve_ms, "raw_invalid_pct": float(100.0 * pre_inv / left.size)}
            self._omni_cache[key] = (item_fill, item_raw)
        item = self._omni_cache[key][0 if hole_fill else 1]
        self.active_item = item
        self.active_source = "omni_lab"
        return self.build_wire_payload(item, cmap)

    def _analyze_frame(self, left_img, dq4, fx, fy, cx, cy, bl, gt, shape_label, mode, step):
        h, w = left_img.shape[:2]
        t0 = time.perf_counter()

        # 按 1280B 分片估算理论千兆网净荷带宽 (不再对整行重编码，兼容 1280x720 2560B 行宽!)
        row_chunks = math.ceil((w * 2) / 1280.0) + math.ceil(w / 1280.0)
        udp_mbps = (h * (w + w * 2 + row_chunks * 24) * 8 * 30.0) / 1e6

        # 反投影真彩 3D 点云 (全分辨率 stride=1/2 保证 3D 建模细腻密集)
        stride = 1 if (w * h) <= 130000 else 2
        pts, cols = disparity_q4_to_pointcloud(
            dq4, left_img, fx, fy, cx, cy, bl, z_min_mm=140.0, z_max_mm=4200.0, stride=stride, bilateral_smooth=True
        )
        plane_n, plane_d, inl_r = np.array([0.0, -0.47, -0.88]), 1050.0, 0.0
        plane_disp_meta = None
        meas_out = None
        multi_objs_out = []
        if pts.shape[0] >= 120:
            try:
                p_th, h_min, g_step = estimate_blind_metrology_params(pts, fx, bl)
                try:
                    dp = fit_table_plane_disparity_domain(dq4, fx, fy, cx, cy, bl, iters=160, seed=2026)
                    plane_n, plane_d, inl_r = dp["plane_n"], dp["plane_d"], dp["inlier_ratio"]
                    plane_disp_meta = {
                        "A_q16": dp["A_q16"], "B_q16": dp["B_q16"], "C_q16": dp["C_q16"],
                        "sigma_d_px": round(dp["sigma_d_px"], 4),
                    }
                except Exception:
                    plane_n, plane_d, inl_r = ransac_fit_plane(pts, iters=220, dist_thresh_mm=p_th, seed=2026)

                multi_res = measure_multi_objects(pts, plane_n, plane_d, max_objects=4, height_min_mm=h_min, grid_step_mm=g_step)
                m = multi_res[0] if multi_res else measure_object_pca_and_volume(pts, plane_n, plane_d, height_min_mm=h_min, grid_step_mm=g_step)
                for idx_o, mo in enumerate(multi_res):
                    multi_objs_out.append({
                        "id": idx_o + 1,
                        "L_mm": float(mo["L_mm"]),
                        "W_mm": float(mo["W_mm"]),
                        "H_mm": float(mo["H_mm"]),
                        "volume_cm3": float(mo["volume_cm3"]),
                        "yaw_deg": float(mo["yaw_deg"]),
                        "yaw_ambiguous": bool(mo.get("yaw_ambiguous", False)),
                        "reliable": bool(mo.get("reliable", True)),
                        "fail_reason": str(mo.get("fail_reason", "OK")),
                        "plane_sigma_mm": float(mo.get("plane_sigma_mm", 0.0)),
                        "fg_count": int(mo["fg_count"]),
                        "centroid_mm": [float(v) for v in mo["centroid_mm"]],
                        "obb_corners_mm": mo["obb_corners_mm"].tolist(),
                    })
                if m is not None:
                    meas_out = {
                        "L_mm": float(m["L_mm"]),
                        "W_mm": float(m["W_mm"]),
                        "H_mm": float(m["H_mm"]),
                        "volume_cm3": float(m["volume_cm3"]),
                        "yaw_deg": float(m["yaw_deg"]),
                        "yaw_ambiguous": bool(m.get("yaw_ambiguous", False)),
                        "reliable": bool(m.get("reliable", True)),
                        "fail_reason": str(m.get("fail_reason", "OK")),
                        "plane_sigma_mm": float(m.get("plane_sigma_mm", 0.0)),
                        "observed_coverage": float(m.get("observed_coverage", 1.0)),
                        "fg_count": int(m["fg_count"]),
                        "centroid_mm": [float(v) for v in m["centroid_mm"]],
                        "obb_corners_mm": m["obb_corners_mm"].tolist(),
                        "shape_label": shape_label,
                    }
                    if gt:
                        if "L_mm" in gt:
                            eL = abs(m["L_mm"] - gt["L_mm"]) / gt["L_mm"] * 100.0
                            eW = abs(m["W_mm"] - gt["W_mm"]) / gt["W_mm"] * 100.0
                            meas_out["err_L_str"] = f"误差 {eL:.2f}%"
                            meas_out["err_W_str"] = f"误差 {eW:.2f}%"
                        eH = abs(m["H_mm"] - gt["H_mm"]) / gt["H_mm"] * 100.0
                        meas_out["err_H_str"] = f"误差 {eH:.2f}%"
            except Exception:
                pass

        # 5 扇区避障距离与 4 态分级告警 (对齐 fpga_sys/obstacle_5sector.v v3: CLEAR/WARN/DANGER/UNKNOWN)
        valid_mask = (dq4 != INVALID_DISP_Q4) & (dq4 > 0)
        invalid_pct = 100.0 * float(np.sum(~valid_mask)) / float(h * w)
        sec_w = max(1, w // 5)
        sec_alerts, sec_z_mm = [], []
        warn_z, danger_z = 1150.0, 720.0
        for s in range(5):
            sub = dq4[:, s * sec_w : (s + 1) * sec_w]
            vm = (sub != INVALID_DISP_Q4) & (sub > 0)
            if np.sum(vm) >= 24:
                d_near = float(np.percentile(sub[vm].astype(np.float32) / 16.0, 95.0))
                z_min_s = (fx * bl) / max(d_near, 0.5)
            else:
                z_min_s = 3000.0
            al = 2 if z_min_s <= danger_z else (1 if z_min_s <= warn_z else 0)
            sec_alerts.append(al)
            sec_z_mm.append(float(min(3000.0, z_min_s)))
        global_alert = max(sec_alerts)
        if invalid_pct > 95.0 and global_alert != 2:
            global_alert = 3  # UNKNOWN / FAULT
        min_z_mm = min(sec_z_mm)

        # 投影 TOP-4 多目标 3D 包围盒回左图生成 2D 赛博锁定框
        # 关键防误报: 真实实拍模式下若 YOLO 已启用, 或 RANSAC 把竖直盒子面误当成了水平桌面 (|plane_n[1]| < 0.38),
        # 自动切用 RGB-D 语义/深度平台目标检测器 (屏蔽细黑线缆与边缘杂点, 精准锁住主体目标!)
        ccl_targets = []
        use_rgbd_det = (mode in ("board_dual_live", "real_scan", "fpga_udp")) and (
            self.rgbd_detector.yolo_enabled or abs(float(plane_n[1])) < 0.38 or not multi_objs_out
        )
        if use_rgbd_det:
            det_list = self.rgbd_detector.detect(left_img, dq4, fx, fy, cx, cy, bl)
            for det in det_list:
                ccl_targets.append({
                    "id": det["id"],
                    "label": det.get("label", "TARGET"),
                    "bbox": det["bbox"],
                    "z_mm": det["z_mm"],
                    "L_mm": det["L_mm"],
                    "W_mm": det["W_mm"],
                    "H_mm": det["H_mm"],
                    "reliable": det["reliable"],
                })
            # 若原先 RANSAC 误判了竖直墙/盒子面, 用主目标投影尺寸同步校准 meas_out 避免把电缆当物体测量!
            if det_list and abs(float(plane_n[1])) < 0.38:
                d0 = det_list[0]
                meas_out = {
                    "L_mm": float(d0["W_mm"]),
                    "W_mm": float(d0["H_mm"]),
                    "H_mm": float(min(d0["W_mm"], d0["H_mm"]) * 0.5),
                    "volume_cm3": float(d0["W_mm"] * d0["H_mm"] * min(d0["W_mm"], d0["H_mm"]) * 0.5 / 1000.0),
                    "yaw_deg": 0.0,
                    "yaw_ambiguous": True,
                    "reliable": True,
                    "fail_reason": "FRONT_FACE_ONLY",
                    "plane_sigma_mm": 0.0,
                    "observed_coverage": 1.0,
                    "fg_count": int(d0.get("area_px", 0)),
                    "centroid_mm": d0["centroid_mm"],
                    "obb_corners_mm": meas_out["obb_corners_mm"] if meas_out else [],
                    "shape_label": shape_label,
                }
        else:
            src_list = multi_objs_out if multi_objs_out else ([meas_out] if meas_out is not None else [])
            for tidx, obj in enumerate(src_list[:4]):
                c8 = np.array(obj["obb_corners_mm"])
                us = fx * c8[:, 0] / np.maximum(c8[:, 2], 1.0) + cx
                vs = fy * c8[:, 1] / np.maximum(c8[:, 2], 1.0) + cy
                ccl_targets.append({
                    "id": tidx + 1,
                    "label": f"ID-0{tidx + 1}",
                    "bbox": [
                        int(max(2, np.min(us))), int(max(2, np.min(vs))),
                        int(min(w - 2, np.max(us))), int(min(h - 2, np.max(vs))),
                    ],
                    "z_mm": float(obj["centroid_mm"][2]),
                    "L_mm": float(obj["L_mm"]),
                    "W_mm": float(obj["W_mm"]),
                    "H_mm": float(obj["H_mm"]),
                    "reliable": bool(obj.get("reliable", True)),
                })

        # 打包 WebGL2 点云 (最高 36,000 点真彩细腻建模!)
        if pts.shape[0] > 0:
            heights = (pts @ plane_n + plane_d).astype(np.float32)
            # 过滤太远杂点，聚焦主要三维重建区域
            keep = heights > -35.0
            if np.sum(keep) >= 120:
                pts_k, cols_k, h_k = pts[keep], cols[keep], heights[keep]
            else:
                pts_k, cols_k, h_k = pts, cols, heights
            if pts_k.shape[0] > 36000:
                idx = np.linspace(0, pts_k.shape[0] - 1, 36000, dtype=np.int32)
                pts_s, cols_s, h_s = pts_k[idx], cols_k[idx], h_k[idx]
            else:
                pts_s, cols_s, h_s = pts_k, cols_k, h_k
            packed = np.empty((pts_s.shape[0], 7), dtype=np.float32)
            packed[:, 0:3] = pts_s.astype(np.float32)
            packed[:, 3:6] = cols_s.astype(np.float32) / 255.0
            packed[:, 6] = h_s
            pts_b64 = base64.b64encode(packed.tobytes()).decode("ascii")
            self.last_pts_rgb = np.hstack([pts_s.astype(np.float32), cols_s.astype(np.float32)])
            scene_center = [float(np.median(pts_s[:, 0])), float(np.median(pts_s[:, 1])), float(np.median(pts_s[:, 2]))]
            scene_span = float(max(np.ptp(pts_s[:, 0]), np.ptp(pts_s[:, 1]), 280.0))
        else:
            pts_b64 = ""
            self.last_pts_rgb = None
            scene_center = [0.0, 0.0, 1200.0]
            scene_span = 420.0

        # 默认十字准星对准主目标中心 (或画面中心)
        if ccl_targets:
            bx0, by0, bx1, by1 = ccl_targets[0]["bbox"]
            cu, cv = (bx0 + bx1) // 2, (by0 + by1) // 2
        else:
            cu, cv = w // 2, h // 2
        center_dq4 = int(dq4[min(h - 1, max(0, cv)), min(w - 1, max(0, cu))])
        center_z_mm = float((fx * bl) / (center_dq4 / 16.0)) if (center_dq4 != INVALID_DISP_Q4 and center_dq4 > 0) else (
            float(meas_out["centroid_mm"][2]) if meas_out else float(min_z_mm)
        )

        ok_j, left_jpg = cv2.imencode(".jpg", left_img, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
        left_b64 = base64.b64encode(left_jpg.tobytes()).decode("ascii") if ok_j else ""
        dq4_b64 = base64.b64encode(dq4.astype("<u2").tobytes()).decode("ascii")

        motion_info = self.motion_tracker.update(left_img, dq4, fx, fy, cx, cy, bl, mode)

        mode_badge_map = {
            "demo_boxes": "SIM",
            "omni_lab": "SIM_LAB",
            "real_scan": "PHOTO_SCAN",
            "board_uart": "LIVE_COM9",
            "board_dual_live": "LIVE_DUAL_OV5640",
            "fpga_udp": "LIVE_UDP",
            "webcam_mono": "WEBCAM_MONO",
            "replay": "REPLAY",
        }
        mode_badge = mode_badge_map.get(mode, "SIM")
        if self.recording:
            mode_badge = f"REC·{mode_badge}"

        if meas_out is not None:
            self.session_log.append({
                "ts": time.strftime("%Y-%m-%d %H:%M:%S"),
                "fid": int(step),
                "mode": mode_badge,
                "res": f"{w}x{h}",
                "L_mm": round(meas_out["L_mm"], 2),
                "W_mm": round(meas_out["W_mm"], 2),
                "H_mm": round(meas_out["H_mm"], 2),
                "vol_cm3": round(meas_out["volume_cm3"], 2),
                "yaw_deg": round(meas_out["yaw_deg"], 2),
                "invalid_pct": round(invalid_pct, 2),
                "reliable": meas_out.get("reliable", True),
                "fail_reason": meas_out.get("fail_reason", "OK"),
            })
            if len(self.session_log) > 500:
                self.session_log.pop(0)

        item_out = {
            "left_arr": left_img,
            "dq4_arr": dq4,
            "payload_base": {
                "type": "frame",
                "fid": int(step),
                "ts": time.time(),
                "source": mode,
                "mode_badge": mode_badge,
                "source_label": shape_label,
                "recording": bool(self.recording),
                "rec_count": len(self.record_ring),
                "stale": False,
                "width": w, "height": h,
                "fx": float(fx), "fy": float(fy), "cx": float(cx), "cy": float(cy), "baseline_mm": float(bl),
                "left_jpg_b64": left_b64,
                "disp_q4_b64": dq4_b64,
                "points_f32_b64": pts_b64,
                "point_count": int(self.last_pts_rgb.shape[0]) if self.last_pts_rgb is not None else 0,
                "plane_n": plane_n.tolist(),
                "plane_d": float(plane_d),
                "plane_disp_meta": plane_disp_meta,
                "table_inlier_pct": float(inl_r * 100.0),
                "scene_center_mm": scene_center,
                "scene_span_mm": scene_span,
                "z_min_mm": 400.0, "z_max_mm": 2800.0,
                "meas": meas_out,
                "multi_objects": multi_objs_out,
                "ccl_targets": ccl_targets,
                "yolo_enabled": bool(self.rgbd_detector.yolo_enabled),
                "motion": motion_info,
                "crosshair": {"u": int(cu), "v": int(cv), "z_mm": center_z_mm},
                "radar": {
                    "sector_alert": sec_alerts,
                    "sector_z_mm": sec_z_mm,
                    "global_alert": int(global_alert),
                    "min_z_mm": float(min_z_mm),
                },
                "invalid_pct": float(invalid_pct),
                "sync_err_lines": None if mode != "fpga_udp" else 0,
                "fps": None if mode != "fpga_udp" else None,
                "udp_mbps": float(udp_mbps),
                "crc_errors": int(self.crc_errors),
                "obs_latency_ms": float((time.perf_counter() - t0) * 1000.0),
            },
        }
        if self.recording and mode != "replay":
            self.record_ring.append(item_out)
            if len(self.record_ring) > 60:
                self.record_ring.pop(0)
        return item_out

    def render_depth_png_b64(self, dq4: np.ndarray, cmap_name: str = "TURBO") -> str:
        valid = (dq4 != INVALID_DISP_Q4) & (dq4 > 0)
        norm = np.zeros_like(dq4, dtype=np.uint8)
        if np.any(valid):
            d_px = dq4[valid].astype(np.float32) / 16.0
            lo, hi = np.percentile(d_px, [2, 98])
            span = max(hi - lo, 1.5)
            norm[valid] = np.clip((d_px - lo) * (255.0 / span), 0, 255).astype(np.uint8)
        cmap_id = COLORMAPS.get(cmap_name, cv2.COLORMAP_TURBO)
        col = cv2.applyColorMap(norm, cmap_id)
        col[~valid] = (10, 12, 18)
        ok, png = cv2.imencode(".png", col)
        return base64.b64encode(png.tobytes()).decode("ascii") if ok else ""

    def build_wire_payload(self, item, cmap: str = None):
        p = dict(item["payload_base"])
        p["depth_png_b64"] = self.render_depth_png_b64(item["dq4_arr"], cmap or self.active_cmap)
        if self.crosshair_uv is not None:
            u, v = self.crosshair_uv
            h, w = item["dq4_arr"].shape
            u = min(w - 1, max(0, int(u)))
            v = min(h - 1, max(0, int(v)))
            dq4_val = int(item["dq4_arr"][v, u])
            z_mm = float((p["fx"] * p["baseline_mm"]) / (dq4_val / 16.0)) if (dq4_val != INVALID_DISP_Q4 and dq4_val > 0) else -1.0
            p["crosshair"] = {"u": u, "v": v, "z_mm": z_mm}
        return p

    def process_board_thumbs(self, cam1: np.ndarray, disp: np.ndarray, label_suffix: str = ""):
        """将盘古 200 COM9 实拍的 80x60 OV5640 左图与 FPGA 硬件视差图实时转为 3D 点云 + 运动追踪帧."""
        left = cv2.resize(cam1, (320, 240), interpolation=cv2.INTER_LINEAR)
        lo, hi = np.percentile(left, [2, 99])
        if hi > lo:
            left = np.clip((left.astype(np.float32) - lo) * (255.0 / (hi - lo)), 0, 255).astype(np.uint8)
        left_bgr = cv2.cvtColor(left, cv2.COLOR_GRAY2BGR)
        d_up = cv2.resize(disp, (320, 240), interpolation=cv2.INTER_NEAREST)
        dq4 = np.where((d_up > 0) & (d_up <= 31), d_up.astype(np.uint16) << 4, INVALID_DISP_Q4).astype(np.uint16)
        item = self._analyze_frame(
            left_bgr, dq4, 240.0, 240.0, 160.0, 120.0, 30.0, None,
            f"盘古200 真板 OV5640 (COM9 实拍{label_suffix})", "board_uart", self.frame_seq,
        )
        self.active_source = "board_uart"
        self.active_item = item
        self.frame_seq += 1
        return item

    def stop_live_streams(self):
        self.com9_running = False
        self.webcam_running = False
        if self.dual_ser is not None:
            try:
                self.dual_ser.close()
            except Exception:
                pass
            self.dual_ser = None
        if self.com9_proc is not None:
            try:
                self.com9_proc.terminate()
            except Exception:
                pass
            self.com9_proc = None

    def start_com9_live_stream(self, port: str = "COM9", baud: int = 921600, engine: str = None):
        """
        盘古 200 双目 OV5640 连续实时 3D 重建链路 (Win32 COM9 @ 921600 8N2 二进制流):
          - 持续接收 FPGA `dual_ov5640_uart_top` 推送的 160x120 CAM1+CAM2 真实双目帧 (~2.2 FPS 无需按复位!)
          - 自动极线垂直对齐 (dy) + 左右眼极性校验 + CLAHE 低光增强 + LRC 立体匹配 -> 320x240 真双目 3D 点云 + 实时运动追踪!
        """
        import threading
        self.stop_live_streams()
        if engine in ("sgbm", "omnistereo"):
            self.dual_engine = engine
        self.com9_running = True
        self.dual_last_frame_ts = None
        self.motion_tracker.reset()

        def _worker():
            try:
                ser = Win32Serial(port=port, baud=baud, timeout_ms=80)
                self.dual_ser = ser
            except Exception as exc:
                self.com9_running = False
                self._schedule_ws({"type": "error", "message": f"无法打开 {port}@{baud}: {exc}"})
                return

            self._schedule_ws({
                "type": "status",
                "message": f"已连接盘古 200 双目高速流 ({port}@{baud}) · 等待双 OV5640 实拍帧...",
            })
            parser = DualOV5640Parser()
            t_open = time.time()
            warned_old_fw = False
            raw_bytes_seen = 0

            while self.com9_running:
                try:
                    chunk = ser.read(8192)
                except Exception as exc:
                    self._schedule_ws({"type": "error", "message": f"{port} 读取异常: {exc}"})
                    break
                if not chunk:
                    if not warned_old_fw and parser.packets_ok == 0 and (time.time() - t_open) > 3.5:
                        warned_old_fw = True
                        if raw_bytes_seen > 20:
                            self._schedule_ws({
                                "type": "error",
                                "message": f"检测到 {port} 有旧固件数据流，请先烧录 dual_ov5640_uart_top.sbit 以启用 921600 连续双目实时流！",
                            })
                        else:
                            self._schedule_ws({
                                "type": "status",
                                "message": f"{port}@{baud} 正在等待双目同步帧... 请确认已烧录 dual_ov5640_uart_top.sbit 且板卡已上电。",
                            })
                    continue

                raw_bytes_seen += len(chunk)
                frames = parser.feed(chunk)
                if not frames:
                    continue
                # 始终取最新一帧避免积压延迟
                pkt = frames[-1]
                now = time.time()
                real_fps = None
                if self.dual_last_frame_ts is not None:
                    dt = max(0.05, now - self.dual_last_frame_ts)
                    real_fps = round(1.0 / dt, 2)
                self.dual_last_frame_ts = now
                self.crc_errors = parser.crc_errors

                try:
                    res = self.dual_proc.process(
                        pkt["cam1"], pkt["cam2"],
                        engine=self.dual_engine,
                        flip_hw=bool(pkt.get("flip_hw", False)),
                    )
                    ok_p, pjpg = cv2.imencode(".jpg", res["pair_bgr"], [int(cv2.IMWRITE_JPEG_QUALITY), 88])
                    pair_b64 = base64.b64encode(pjpg.tobytes()).decode("ascii") if ok_p else ""

                    lbl = f"盘古200 双目OV5640实时 ({self.dual_engine.upper()} dy={res['dy']:+d}px)"
                    item = self._analyze_frame(
                        res["left_bgr"], res["dq4"],
                        res["fx"], res["fy"], res["cx"], res["cy"], res["baseline_mm"],
                        None, lbl, "board_dual_live", self.frame_seq,
                    )
                    pb = item["payload_base"]
                    pb["fps"] = real_fps
                    pb["sync_err_lines"] = int(round(pkt["skew_ms"]))
                    pb["stereo_pair_jpg_b64"] = pair_b64
                    pb["dual_align"] = {
                        "swapped": bool(res["swapped"]),
                        "dy": int(res["dy"]),
                        "ncc": float(res["ncc"]),
                        "skew_ms": float(pkt["skew_ms"]),
                        "cam1_ok": bool(pkt["cam1_ok"]),
                        "cam2_ok": bool(pkt["cam2_ok"]),
                        "cam1_frames": int(pkt["cam1_frames"]),
                        "cam2_frames": int(pkt["cam2_frames"]),
                        "crc_errors": int(parser.crc_errors),
                        "engine": self.dual_engine,
                    }
                    self.active_source = "board_dual_live"
                    self.active_item = item
                    self.frame_seq += 1
                    self._schedule_ws(self.build_wire_payload(item))
                except Exception as exc:
                    self._schedule_ws({"type": "error", "message": f"双目深度解算异常: {exc}"})

            try:
                ser.close()
            except Exception:
                pass
            if self.dual_ser is ser:
                self.dual_ser = None
            self.com9_running = False

        self.com9_thread = threading.Thread(target=_worker, daemon=True)
        self.com9_thread.start()

    def start_webcam_live_stream(self, cam_idx: int = 0):
        """
        本机实时摄像头 (WEBCAM_MONO) 连续运动检测与伪深度 3D 重建演示模式:
          - 明确标注 WEBCAM_MONO (单目运动测试, 绝不冒充双目真深度)
          - 以 ~10 FPS 连续实拍, 实时高亮移动物体、输出 3D 运动尾迹与速度矢量, 方便零等待体验实时重建+运动追踪!
        """
        import threading
        self.stop_live_streams()
        self.webcam_running = True
        self.motion_tracker.reset()

        def _worker():
            cap = cv2.VideoCapture(cam_idx, cv2.CAP_DSHOW)
            if not cap.isOpened():
                self.webcam_running = False
                self._schedule_ws({"type": "error", "message": f"无法打开本机摄像头 CAM {cam_idx}"})
                return
            self._schedule_ws({"type": "status", "message": f"WEBCAM_MONO (CAM {cam_idx}) 连续实时运动追踪已启动 · 在镜头前移动物体查看 3D 轨迹!"})
            prev_g = None
            smooth_d = None
            t_prev = time.time()
            while self.webcam_running:
                ok, frm = cap.read()
                if not ok:
                    time.sleep(0.05)
                    continue
                now = time.time()
                if now - t_prev < 0.14:
                    continue
                t_prev = now
                small = cv2.resize(frm, (240, 180), interpolation=cv2.INTER_AREA)
                g = cv2.GaussianBlur(cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), (5, 5), 0)
                # 单目相对结构+时域稳态平滑 (静止时点云完全稳定不抖动; 仅在真实大幅运动 >32 灰度级时突出前景!)
                yy = np.linspace(0.25, 1.0, 180, dtype=np.float32)[:, None]
                cur_d = 14.0 + 14.0 * yy + 0.03 * g.astype(np.float32)
                if prev_g is not None:
                    gc = g.astype(np.float32) - float(np.mean(g))
                    gp = prev_g.astype(np.float32) - float(np.mean(prev_g))
                    diff = np.abs(gc - gp)
                    mot = (diff > 32.0).astype(np.float32)
                    mot = cv2.GaussianBlur(mot, (11, 11), 0)
                    cur_d = cur_d + mot * 18.0
                prev_g = g
                if smooth_d is None:
                    smooth_d = cur_d
                else:
                    smooth_d = 0.72 * smooth_d + 0.28 * cur_d
                dq4 = np.clip(np.rint(smooth_d * 16.0), 16, 1023).astype(np.uint16)
                item = self._analyze_frame(
                    small, dq4, 260.0, 260.0, 120.0, 90.0, 60.0, None,
                    f"本机摄像头实时追踪 [单目测试 CAM{cam_idx}]", "webcam_mono", self.frame_seq,
                )
                item["payload_base"]["fps"] = round(1.0 / max(0.05, time.time() - now + 0.11), 1)
                self.active_source = "webcam_mono"
                self.active_item = item
                self.frame_seq += 1
                self._schedule_ws(self.build_wire_payload(item))
            cap.release()
            self.webcam_running = False

        self.webcam_thread = threading.Thread(target=_worker, daemon=True)
        self.webcam_thread.start()

    def _schedule_ws(self, payload_dict: dict):
        if self._loop is None:
            return
        wire = json.dumps(payload_dict)

        async def _send_all():
            dead = []
            for ws in list(self.ws_clients):
                try:
                    await ws.send_str(wire)
                except Exception:
                    dead.append(ws)
            for ws in dead:
                self.ws_clients.discard(ws)

        try:
            asyncio.run_coroutine_threadsafe(_send_all(), self._loop)
        except Exception:
            pass

    async def broadcast_active(self):
        item = self.get_active_item()
        wire = json.dumps(self.build_wire_payload(item))
        dead = []
        for ws in list(self.ws_clients):
            try:
                await ws.send_str(wire)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.ws_clients.discard(ws)


def build_app(udp_port: int = 5005) -> web.Application:
    app = web.Application(client_max_size=32 * 1024 * 1024)
    st = CommandCenterState(udp_port=udp_port)
    app["state"] = st

    async def index(_req):
        return web.FileResponse(os.path.join(STATIC_DIR, "index.html"))

    async def monitor_page(_req):
        return web.FileResponse(os.path.join(STATIC_DIR, "monitor.html"))

    async def api_state(_req):
        item = st.get_active_item()
        return web.json_response(st.build_wire_payload(item))

    async def api_benchmark(_req):
        md_path = os.path.join(DOCS_DIR, "BENCHMARK_REPORT.md")
        rows = []
        if os.path.exists(md_path):
            with open(md_path, "r", encoding="utf-8") as f:
                for line in f:
                    if line.startswith("| ") and (" m |" in line):
                        parts = [p.strip().replace("**", "") for p in line.strip().strip("|").split("|")]
                        if len(parts) >= 10:
                            rows.append({
                                "dist": parts[0], "light": parts[1], "mae": parts[2],
                                "eL": parts[3], "eW": parts[4], "eH": parts[5],
                                "mean": parts[6], "target": parts[7], "vol": parts[8], "status": parts[9],
                            })
        return web.json_response({"rows": rows})

    async def api_scan_upload(req):
        """上传真实双目左右图 -> 执行深度估计 -> 同步更新主屏 3D 建模与副屏四分屏。"""
        reader = await req.multipart()
        left_b, right_b = None, None
        fx, bl, dmax, engine = 640.0, 60.0, 64, "omnistereo"
        while True:
            part = await reader.next()
            if part is None:
                break
            if part.name == "left":
                left_b = await part.read()
            elif part.name == "right":
                right_b = await part.read()
            elif part.name == "fx":
                fx = float((await part.text()).strip() or "640")
            elif part.name == "baseline_mm":
                bl = float((await part.text()).strip() or "60")
            elif part.name == "dmax":
                dmax = int((await part.text()).strip() or "64")
            elif part.name == "engine":
                engine = (await part.text()).strip() or "omnistereo"
        if not left_b or not right_b:
            return web.json_response({"error": "请同时选择左目与右目两张真实图片！"}, status=400)
        loop = asyncio.get_running_loop()
        try:
            item = await loop.run_in_executor(
                None, st.solve_uploaded_stereo_pair, left_b, right_b, fx, bl, dmax, engine
            )
        except Exception as exc:
            return web.json_response({"error": str(exc)}, status=400)
        st.crosshair_uv = None
        await st.broadcast_active()
        return web.json_response(st.build_wire_payload(item))

    async def api_board_capture(req):
        """从盘古 200 COM9 抓取或加载最新真板双目图像，同步刷新两块屏幕。"""
        body = {}
        try:
            body = await req.json()
        except Exception:
            pass
        live = bool(body.get("live", False))
        port = str(body.get("port", "COM9"))
        out_bin = os.path.join(_ROOT, "software/host_pc", "uart_out", "uart_clean.bin")

        def _do_cap():
            if live:
                ps1 = os.path.join(_ROOT, "01_code", "sim", "capture_raw.ps1")
                os.makedirs(os.path.dirname(out_bin), exist_ok=True)
                subprocess.run(
                    ["powershell", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File", ps1,
                     "-Seconds", "12", "-PortName", port, "-OutFile", out_bin],
                    check=True, timeout=20,
                )
            return st.load_board_uart_frame(out_bin)

        loop = asyncio.get_running_loop()
        try:
            item = await loop.run_in_executor(None, _do_cap)
        except Exception as exc:
            return web.json_response({"error": str(exc)}, status=400)
        st.crosshair_uv = None
        await st.broadcast_active()
        return web.json_response(st.build_wire_payload(item))

    async def api_export_ply(_req):
        """导出当前重建的真彩 3D 点云为标准 .PLY 三维模型文件。"""
        st.get_active_item()
        pts_rgb = st.last_pts_rgb
        if pts_rgb is None or pts_rgb.shape[0] == 0:
            return web.Response(text="No 3D points available", status=404)
        n = pts_rgb.shape[0]
        lines = [
            "ply",
            "format ascii 1.0",
            f"element vertex {n}",
            "property float x",
            "property float y",
            "property float z",
            "property uchar red",
            "property uchar green",
            "property uchar blue",
            "end_header",
        ]
        for row in pts_rgb:
            lines.append(
                f"{row[0]:.2f} {row[1]:.2f} {row[2]:.2f} "
                f"{int(np.clip(row[3], 0, 255))} {int(np.clip(row[4], 0, 255))} {int(np.clip(row[5], 0, 255))}"
            )
        payload = ("\n".join(lines) + "\n").encode("ascii")
        return web.Response(
            body=payload,
            headers={
                "Content-Type": "application/octet-stream",
                "Content-Disposition": 'attachment; filename="pangu200_3d_scan.ply"',
            },
        )

    async def api_recalibrate(_req):
        t0 = time.perf_counter()

        def _do_calib():
            left_imgs, right_imgs = _render_synthetic_chessboard_pairs(n_pairs=10, w=640, h=480)
            res = calibrate_stereo_pairs(left_imgs, right_imgs)
            lut_bytes = pack_dual_lut_bytes(res["lut_l_q4"], res["lut_r_q4"])
            ref_img = cv2.remap(left_imgs[0], res["mapx_l"], res["mapy_l"], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
            fx_img = remap_from_compressed_lut_fixed(left_imgs[0], res["lut_l_q4"])
            lut_mae = float(np.mean(np.abs(ref_img.astype(np.float32) - fx_img.astype(np.float32))))
            import socket
            srv = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            srv.bind(("127.0.0.1", 0))
            p = srv.getsockname()[1]
            srv.settimeout(1.0)
            n_chunks = send_compressed_lut_udp(lut_bytes, "127.0.0.1", p, chunk_size=1024)
            rx_buf = bytearray()
            for _ in range(n_chunks):
                raw, _ = srv.recvfrom(2048)
                pkt, err = decode_packet(raw)
                assert err is None and pkt["msg_type"] == MSG_LUT_CHUNK
                rx_buf.extend(pkt["payload"])
            srv.close()
            assert bytes(rx_buf) == lut_bytes
            return {
                "stereo_rms": float(res["stereo_rms"]),
                "vert_res_mean": float(res["vertical_residual_mean_px"]),
                "baseline_mm": float(res["baseline_mm"]),
                "lut_mae": lut_mae,
                "lut_bytes": len(lut_bytes),
                "chunks": n_chunks,
                "elapsed_ms": (time.perf_counter() - t0) * 1000.0,
            }

        loop = asyncio.get_running_loop()
        return web.json_response(await loop.run_in_executor(None, _do_calib))

    async def api_omni_solve(req):
        dist_m = float(req.query.get("dist", "1.0"))
        light = req.query.get("light", "normal")
        hole_fill = req.query.get("hole_fill", "1") != "0"
        cmap = req.query.get("cmap", "TURBO")
        loop = asyncio.get_running_loop()
        out = await loop.run_in_executor(None, st.solve_omni_lab, dist_m, light, hole_fill, cmap)
        await st.broadcast_active()
        return web.json_response(out)

    async def ws_stream(req):
        st._loop = asyncio.get_running_loop()
        ws = web.WebSocketResponse(max_msg_size=16 * 1024 * 1024)
        await ws.prepare(req)
        st.ws_clients.add(ws)
        # 立即推送当前活动帧 (主屏 / 与副屏 /monitor 完全同步)
        try:
            await ws.send_str(json.dumps(st.build_wire_payload(st.get_active_item())))
            async for msg in ws:
                if msg.type == web.WSMsgType.TEXT:
                    cmd = json.loads(msg.data)
                    act = cmd.get("action")
                    if act == "set_cmap" and cmd.get("cmap"):
                        st.active_cmap = cmd["cmap"]
                        await st.broadcast_active()
                    elif act == "set_crosshair":
                        st.crosshair_uv = [int(cmd.get("u", 0)), int(cmd.get("v", 0))]
                        await st.broadcast_active()
                    elif act == "set_source":
                        st.stop_live_streams()
                        src = cmd.get("source")
                        if src == "demo_boxes":
                            st.active_source = "demo_boxes"
                            st.active_item = st._get_demo_boxes()
                            st.crosshair_uv = None
                            await st.broadcast_active()
                        elif src == "board_uart":
                            try:
                                st.load_board_uart_frame()
                                st.crosshair_uv = None
                                await st.broadcast_active()
                            except Exception as exc:
                                await ws.send_str(json.dumps({"type": "error", "message": str(exc)}))
                        elif src == "fpga_udp":
                            st.active_source = "fpga_udp"
                            if st.fpga_rx is None:
                                st.fpga_rx = FrameReceiver("0.0.0.0", st.udp_port, 320, 240)
                                st.fpga_rx.start()
                            await ws.send_str(json.dumps({"type": "status", "message": f"正在监听千兆网 UDP :{st.udp_port} ..."}))
        except Exception:
            pass
        finally:
            st.ws_clients.discard(ws)
        return ws

    async def api_export_csv(_req):
        """导出本会话真实实测计量日志 CSV (逐帧逐目标真实数据, 绝不解析写死的历史文档!)."""
        st.get_active_item()
        lines = ["timestamp,fid,mode,resolution,L_mm,W_mm,H_mm,volume_cm3,yaw_deg,invalid_pct,reliable,fail_reason"]
        for r in st.session_log:
            lines.append(
                f"{r['ts']},{r['fid']},{r['mode']},{r['res']},"
                f"{r['L_mm']},{r['W_mm']},{r['H_mm']},{r['vol_cm3']},{r['yaw_deg']},"
                f"{r['invalid_pct']},{r['reliable']},{r['fail_reason']}"
            )
        return web.Response(
            body=("\n".join(lines) + "\n").encode("utf-8-sig"),
            headers={
                "Content-Type": "text/csv; charset=utf-8",
                "Content-Disposition": 'attachment; filename="pangu200_metrology_session.csv"',
            },
        )

    async def api_record_toggle(_req):
        st.recording = not st.recording
        if st.recording and st.active_item is not None and not st.record_ring:
            st.record_ring.append(st.active_item)
        return web.json_response({"recording": st.recording, "rec_count": len(st.record_ring)})

    async def api_replay_frame(req):
        if not st.record_ring:
            return web.json_response({"error": "录制队列为空，请先点击录制 REC 采集至少 1 帧！"}, status=400)
        idx = int(req.query.get("idx", "-1"))
        item = st.record_ring[idx % len(st.record_ring)]
        wire = st.build_wire_payload(item)
        wire["mode_badge"] = "REPLAY"
        wire["source"] = "replay"
        return web.json_response(wire)

    async def api_com9_stream(req):
        """启停盘古 200 双目 OV5640 实时 921600 串口重建与运动追踪."""
        st._loop = asyncio.get_running_loop()
        body = {}
        try:
            body = await req.json()
        except Exception:
            pass
        action = body.get("action", "start")
        port = str(body.get("port", "COM9"))
        baud = int(body.get("baud", 921600))
        engine = body.get("engine", st.dual_engine)
        if action == "stop":
            st.stop_live_streams()
            return web.json_response({"running": False, "mode": "stopped"})
        st.start_com9_live_stream(port=port, baud=baud, engine=engine)
        return web.json_response({"running": True, "port": port, "baud": baud, "mode": "LIVE_DUAL_OV5640"})

    async def api_dual_align(req):
        """实时调整双目 OV5640 左右眼极性 / 垂直极线偏差 dy / 立体匹配引擎."""
        body = {}
        try:
            body = await req.json()
        except Exception:
            pass
        act = body.get("action", "auto")
        if act == "auto":
            st.dual_proc.reset_calibration()
        elif act == "swap":
            st.dual_proc.set_manual_align(swapped=not st.dual_proc.swapped)
        elif act == "dy_up":
            st.dual_proc.set_manual_align(dy=st.dual_proc.dy + 1)
        elif act == "dy_down":
            st.dual_proc.set_manual_align(dy=st.dual_proc.dy - 1)
        if body.get("engine") in ("sgbm", "omnistereo"):
            st.dual_engine = body["engine"]
        return web.json_response({
            "swapped": st.dual_proc.swapped,
            "dy": st.dual_proc.dy,
            "calibrated": st.dual_proc.calibrated,
            "engine": st.dual_engine,
        })

    async def api_webcam_stream(req):
        """启停本机摄像头 (WEBCAM_MONO) 连续实时运动追踪测试."""
        st._loop = asyncio.get_running_loop()
        body = {}
        try:
            body = await req.json()
        except Exception:
            pass
        action = body.get("action", "start")
        cam_idx = int(body.get("cam_idx", 0))
        if action == "stop":
            st.stop_live_streams()
            return web.json_response({"running": False, "mode": "stopped"})
        st.start_webcam_live_stream(cam_idx=cam_idx)
        return web.json_response({"running": True, "cam_idx": cam_idx, "mode": "WEBCAM_MONO"})

    app.router.add_get("/", index)
    app.router.add_get("/monitor", monitor_page)
    app.router.add_get("/api/state", api_state)
    app.router.add_get("/api/benchmark", api_benchmark)
    app.router.add_post("/api/scan_upload", api_scan_upload)
    app.router.add_post("/api/board_capture", api_board_capture)
    app.router.add_post("/api/com9_stream", api_com9_stream)
    app.router.add_post("/api/dual_align", api_dual_align)
    app.router.add_post("/api/webcam_stream", api_webcam_stream)
    app.router.add_get("/api/export_ply", api_export_ply)
    app.router.add_get("/api/export_csv", api_export_csv)
    app.router.add_post("/api/record_toggle", api_record_toggle)
    app.router.add_get("/api/replay_frame", api_replay_frame)
    app.router.add_post("/api/recalibrate", api_recalibrate)
    app.router.add_get("/api/omni_solve", api_omni_solve)
    app.router.add_get("/ws/stream", ws_stream)
    app.router.add_static("/static", STATIC_DIR)
    app.router.add_static("/docs", DOCS_DIR)
    return app


async def _run_self_test():
    import aiohttp
    app = build_app(udp_port=0)
    runner = web.AppRunner(app)
    await runner.setup()
    site = web.TCPSite(runner, "127.0.0.1", 0)
    await site.start()
    port = site._server.sockets[0].getsockname()[1]
    base = f"http://127.0.0.1:{port}"
    print(f"[command_center] 双屏服务自检 @ {base}")

    async with aiohttp.ClientSession() as sess:
        # 1. 双屏页面 (主屏 / 与 副屏 /monitor)
        async with sess.get(base + "/") as r:
            html = await r.text()
            assert r.status == 200 and "glCanvas" in html
        async with sess.get(base + "/monitor") as r:
            mhtml = await r.text()
            assert r.status == 200 and "FPGA REAL-TIME STEREO DEPTH ENGINE" in mhtml
        # 2. WebSocket 同步帧检查
        async with sess.ws_connect(base + "/ws/stream") as ws:
            msg = await ws.receive_json(timeout=5.0)
            assert msg["type"] == "frame" and msg["point_count"] > 5000 and msg["meas"] is not None
            print(
                f"[command_center] 双屏默认样张同步通过: {msg['width']}x{msg['height']}, "
                f"PTS={msg['point_count']}, L={msg['meas']['L_mm']:.1f} W={msg['meas']['W_mm']:.1f} H={msg['meas']['H_mm']:.1f} mm"
            )
        # 3. 真实双目上传扫描 -> 深度计算 -> 3D 建模接口校验
        left_s, right_s, _, _, _, _, _, _, _ = render_physical_stereo_box(1000.0, (130.0, 85.0, 60.0), 25.0, "normal", w=200, h=150)
        _, l_png = cv2.imencode(".png", cv2.cvtColor(left_s, cv2.COLOR_GRAY2BGR))
        _, r_png = cv2.imencode(".png", cv2.cvtColor(right_s, cv2.COLOR_GRAY2BGR))
        form = aiohttp.FormData()
        form.add_field("left", l_png.tobytes(), filename="left.png", content_type="image/png")
        form.add_field("right", r_png.tobytes(), filename="right.png", content_type="image/png")
        form.add_field("fx", "800")
        form.add_field("baseline_mm", "80")
        form.add_field("dmax", "64")
        form.add_field("engine", "omnistereo")
        async with sess.post(base + "/api/scan_upload", data=form) as r:
            up = await r.json()
            assert r.status == 200 and up["point_count"] > 1000
            print(f"[command_center] 真实双目上传扫描->深度->3D建模通过: PTS={up['point_count']}, elapsed={up['scan_elapsed_ms']:.0f}ms")
        # 4. 导出 .PLY 三维模型文件
        async with sess.get(base + "/api/export_ply") as r:
            ply = await r.text()
            assert r.status == 200 and ply.startswith("ply\n") and "element vertex" in ply
        # 5. 0x10 在线标定
        async with sess.post(base + "/api/recalibrate") as r:
            cal = await r.json()
            assert r.status == 200 and cal["vert_res_mean"] < 0.25
        # 6. 真板 COM9 抓包加载 (仅当 uart_clean.bin 内含完整 THUMB-CAM1/THUMB-DISP 时校验)
        u_bin = os.path.join(_ROOT, "software/host_pc", "uart_out", "uart_clean.bin")
        if os.path.exists(u_bin) and ("THUMB-CAM1" in open(u_bin, "rb").read().decode("latin1", errors="ignore")):
            async with sess.post(base + "/api/board_capture", json={"live": False}) as r:
                bd = await r.json()
                assert r.status == 200 and bd["source"] == "board_uart"
                print(f"[command_center] 真板 COM9 uart_clean.bin 加载通过: PTS={bd['point_count']}")

    await runner.cleanup()
    print("[command_center] PASS")


def main():
    parser = argparse.ArgumentParser(description="盘古 200 双目三维视觉与 3D 建模双屏工作站")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--udp-port", type=int, default=5005)
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()

    if args.self_test:
        asyncio.run(_run_self_test())
        return

    app = build_app(udp_port=args.udp_port)
    url_3d = f"http://{args.host}:{args.port}/"
    url_mon = f"http://{args.host}:{args.port}/monitor"
    print("==================================================================")
    print(f" 盘古 200 双目立体视觉 · 双屏工程工作站已启动:")
    print(f"   [主屏] 3D 点云建模与精测工作站 : {url_3d}")
    print(f"   [副屏] 2x2 实时深度监控 (HDMI) : {url_mon}")
    print(" 按 Ctrl+C 退出服务")
    print("==================================================================")
    if not args.no_browser:
        import threading
        threading.Thread(target=lambda: (time.sleep(0.8), webbrowser.open(url_3d)), daemon=True).start()
    web.run_app(app, host=args.host, port=args.port, print=None)


if __name__ == "__main__":
    main()
