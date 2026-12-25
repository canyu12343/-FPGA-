#!/usr/bin/env python3
"""
calib_and_lut.py — 成员 C: 双目棋盘格标定、16×16 压缩极线校正 LUT 生成与定点双线性对拍工具

核心契约对齐 (PROJECT_PLAN.md §3):
- 网格步长: 16×16 像素, 节点坐标格式 Q12.4 (int16: 实数坐标 * 16 四舍五入)
- 双线性定点参考函数 `remap_fixed_point` 与 `hardware/fpga_core/remap_bilinear.v` 逐比特对齐
- 自检模式 `--self-test`: 合成带畸变与旋转偏差的双目棋盘格，验证重投影误差与竖直残差 < 0.25 px，
  并导出 64×32 测试向量至 `verification/sim_python/vectors/` 供 Verilog Testbench 0 误差对拍。
"""

import argparse
import json
import os
import struct
import numpy as np
import cv2


GRID_STEP = 16


def generate_compressed_lut(mapx: np.ndarray, mapy: np.ndarray, grid_step: int = GRID_STEP):
    """
    从密集 remap mapx/mapy 采样生成 (GH, GW, 2) int16 Q12.4 压缩网格 LUT.
    边界节点 (gx*grid_step >= w 或 gy*grid_step >= h) 采用线性外延至真实网格坐标,
    彻底消除 720p/VGA 边缘 0.9375 px 截断偏差 (恒等映射误差严格 0.0000 px!).
    """
    h, w = mapx.shape
    gw = (w + grid_step - 1) // grid_step + 1
    gh = (h + grid_step - 1) // grid_step + 1

    def _sample_extrap(arr: np.ndarray, x_t: int, y_t: int) -> float:
        x0 = min(x_t, w - 1)
        y0 = min(y_t, h - 1)
        dx = x_t - x0
        dy = y_t - y0
        v00 = float(arr[y0, x0])
        if dx == 0 and dy == 0:
            return v00
        # 边界一阶双线性外延
        sx_slope = (float(arr[y0, x0]) - float(arr[y0, max(0, x0 - 1)])) if dx > 0 else 0.0
        sy_slope = (float(arr[y0, x0]) - float(arr[max(0, y0 - 1), x0])) if dy > 0 else 0.0
        return v00 + dx * sx_slope + dy * sy_slope

    lut_q4 = np.zeros((gh, gw, 2), dtype=np.int16)
    for gy in range(gh):
        yt = gy * grid_step
        for gx in range(gw):
            xt = gx * grid_step
            sx = int(np.rint(_sample_extrap(mapx, xt, yt) * 16.0))
            sy = int(np.rint(_sample_extrap(mapy, xt, yt) * 16.0))
            sx = max(-32768, min(32767, sx))
            sy = max(-32768, min(32767, sy))
            lut_q4[gy, gx, 0] = sx
            lut_q4[gy, gx, 1] = sy
    return lut_q4


def lut_grid_to_pixel_coords_q4(lut_q4: np.ndarray, w: int, h: int, grid_step: int = GRID_STEP):
    """
    定点双线性网格插值 -> 每像素的 Q12.4 源坐标 (px_q4, py_q4).
    严格对应 FPGA 硬件逻辑 (与 remap_bilinear.v 第一级一致):
      val_q4 = ((16-fx)*(16-fy)*G00 + fx*(16-fy)*G01 + (16-fx)*fy*G10 + fx*fy*G11 + 128) >> 8
    (仅当 grid_step == 16 时精确使用 >>8).
    """
    assert grid_step == 16, "Hardware fixed-point evaluator assumes grid_step == 16"
    yy, xx = np.mgrid[0:h, 0:w]
    bx = xx >> 4
    by = yy >> 4
    fx = xx & 15
    fy = yy & 15

    w00 = (16 - fx) * (16 - fy)
    w01 = fx * (16 - fy)
    w10 = (16 - fx) * fy
    w11 = fx * fy

    px_q4 = np.zeros((h, w), dtype=np.int32)
    py_q4 = np.zeros((h, w), dtype=np.int32)
    for ch, out in ((0, px_q4), (1, py_q4)):
        g = lut_q4[:, :, ch].astype(np.int64)
        g00 = g[by, bx]
        g01 = g[by, bx + 1]
        g10 = g[by + 1, bx]
        g11 = g[by + 1, bx + 1]
        acc = w00 * g00 + w01 * g01 + w10 * g10 + w11 * g11 + 128
        out[:, :] = (acc >> 8).astype(np.int32)
    return px_q4, py_q4


def remap_bilinear_fixed(img: np.ndarray, px_q4: np.ndarray, py_q4: np.ndarray) -> np.ndarray:
    """
    定点双线性像素插值参考模型 (输入 uint8, 坐标 Q12.4):
      out = ((16-ax)*(16-ay)*I00 + ax*(16-ay)*I01 + (16-ax)*ay*I10 + ax*ay*I11 + 128) >> 8
    越界像素输出 0.
    """
    h, w = img.shape[:2]
    ix = px_q4 >> 4
    iy = py_q4 >> 4
    ax = px_q4 & 15
    ay = py_q4 & 15

    valid = (ix >= 0) & (ix < w - 1) & (iy >= 0) & (iy < h - 1)
    ix_c = np.clip(ix, 0, w - 2)
    iy_c = np.clip(iy, 0, h - 2)

    img_i = img.astype(np.int64)
    p00 = img_i[iy_c, ix_c]
    p01 = img_i[iy_c, ix_c + 1]
    p10 = img_i[iy_c + 1, ix_c]
    p11 = img_i[iy_c + 1, ix_c + 1]

    w00 = (16 - ax) * (16 - ay)
    w01 = ax * (16 - ay)
    w10 = (16 - ax) * ay
    w11 = ax * ay

    val = (w00 * p00 + w01 * p01 + w10 * p10 + w11 * p11 + 128) >> 8
    out = np.where(valid, np.clip(val, 0, 255), 0).astype(np.uint8)
    return out


def remap_from_compressed_lut_fixed(img: np.ndarray, lut_q4: np.ndarray) -> np.ndarray:
    """端到端定点 Remap: 压缩 16×16 LUT -> 坐标插值 -> 像素双线性插值."""
    h, w = img.shape[:2]
    px_q4, py_q4 = lut_grid_to_pixel_coords_q4(lut_q4, w, h)
    return remap_bilinear_fixed(img, px_q4, py_q4)


def calibrate_stereo_pairs(
    left_imgs,
    right_imgs,
    board_size=(9, 6),
    square_mm=25.0,
):
    """执行双目棋盘格标定、极线校正与重投影/竖直残差计算."""
    cols, rows = board_size
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * float(square_mm)

    objpoints = []
    imgpoints_l = []
    imgpoints_r = []

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-4)
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE

    img_shape = None
    for im_l, im_r in zip(left_imgs, right_imgs):
        gl = cv2.cvtColor(im_l, cv2.COLOR_BGR2GRAY) if im_l.ndim == 3 else im_l
        gr = cv2.cvtColor(im_r, cv2.COLOR_BGR2GRAY) if im_r.ndim == 3 else im_r
        img_shape = (gl.shape[1], gl.shape[0])

        ret_l, corners_l = cv2.findChessboardCorners(gl, (cols, rows), flags)
        ret_r, corners_r = cv2.findChessboardCorners(gr, (cols, rows), flags)
        if ret_l and ret_r:
            corners_l = cv2.cornerSubPix(gl, corners_l, (5, 5), (-1, -1), criteria)
            corners_r = cv2.cornerSubPix(gr, corners_r, (5, 5), (-1, -1), criteria)
            objpoints.append(objp)
            imgpoints_l.append(corners_l)
            imgpoints_r.append(corners_r)

    if len(objpoints) < 3:
        raise RuntimeError(f"有效双目棋盘格图像不足 3 组 (当前仅 {len(objpoints)} 组)")

    rms_l, K1, D1, _, _ = cv2.calibrateCamera(
        objpoints, imgpoints_l, img_shape, None, None, flags=cv2.CALIB_FIX_K3
    )
    rms_r, K2, D2, _, _ = cv2.calibrateCamera(
        objpoints, imgpoints_r, img_shape, None, None, flags=cv2.CALIB_FIX_K3
    )

    stereo_rms, K1, D1, K2, D2, R, T, E, F = cv2.stereoCalibrate(
        objpoints,
        imgpoints_l,
        imgpoints_r,
        K1,
        D1,
        K2,
        D2,
        img_shape,
        criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6),
        flags=cv2.CALIB_FIX_INTRINSIC,
    )

    R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(
        K1, D1, K2, D2, img_shape, R, T, flags=cv2.CALIB_ZERO_DISPARITY, alpha=-1
    )

    mapx_l, mapy_l = cv2.initUndistortRectifyMap(K1, D1, R1, P1, img_shape, cv2.CV_32FC1)
    mapx_r, mapy_r = cv2.initUndistortRectifyMap(K2, D2, R2, P2, img_shape, cv2.CV_32FC1)

    # 校验校正后角点竖直残差 |y_L - y_R|
    v_res_list = []
    for cl, cr in zip(imgpoints_l, imgpoints_r):
        ul = cv2.undistortPoints(cl, K1, D1, R=R1, P=P1).reshape(-1, 2)
        ur = cv2.undistortPoints(cr, K2, D2, R=R2, P=P2).reshape(-1, 2)
        v_res_list.append(np.abs(ul[:, 1] - ur[:, 1]))
    v_res = np.concatenate(v_res_list)

    lut_l_q4 = generate_compressed_lut(mapx_l, mapy_l, GRID_STEP)
    lut_r_q4 = generate_compressed_lut(mapx_r, mapy_r, GRID_STEP)

    baseline_mm = float(np.linalg.norm(T))
    fx_rect = float(P1[0, 0])
    fy_rect = float(P1[1, 1])
    cx_rect = float(P1[0, 2])
    cy_rect = float(P1[1, 2])

    return {
        "valid_pairs": len(objpoints),
        "image_size": img_shape,
        "rms_left": float(rms_l),
        "rms_right": float(rms_r),
        "stereo_rms": float(stereo_rms),
        "vertical_residual_mean_px": float(np.mean(v_res)),
        "vertical_residual_p95_px": float(np.percentile(v_res, 95)),
        "vertical_residual_max_px": float(np.max(v_res)),
        "baseline_mm": baseline_mm,
        "fx_rect": fx_rect,
        "fy_rect": fy_rect,
        "cx_rect": cx_rect,
        "cy_rect": cy_rect,
        "K1": K1,
        "D1": D1,
        "K2": K2,
        "D2": D2,
        "R": R,
        "T": T,
        "R1": R1,
        "R2": R2,
        "P1": P1,
        "P2": P2,
        "Q": Q,
        "mapx_l": mapx_l,
        "mapy_l": mapy_l,
        "mapx_r": mapx_r,
        "mapy_r": mapy_r,
        "lut_l_q4": lut_l_q4,
        "lut_r_q4": lut_r_q4,
    }


def pack_dual_lut_bytes(lut_l_q4: np.ndarray, lut_r_q4: np.ndarray) -> bytes:
    """按契约 2 打包双目 LUT: 每个节点 (lx_q4, ly_q4, rx_q4, ry_q4) 4x int16 小端序 (8 B)."""
    assert lut_l_q4.shape == lut_r_q4.shape
    combined = np.concatenate([lut_l_q4, lut_r_q4], axis=-1).astype("<i2")
    return combined.tobytes()


def export_remap_test_vectors(out_dir: str):
    """
    导出 64×32 小图块向量至 verification/sim_python/vectors/, 供 hardware/fpga_core/tb_remap_bilinear.v 0 误差对拍:
      - remap_in.hex:      64*32 行 8-bit 灰度像素 (2-digit hex)
      - remap_px_q4.hex:   64*32 行 16-bit Q12.4 X 坐标 (4-digit hex)
      - remap_py_q4.hex:   64*32 行 16-bit Q12.4 Y 坐标 (4-digit hex)
      - remap_gold.hex:    64*32 行 8-bit 定点双线性输出像素 (2-digit hex)
    """
    os.makedirs(out_dir, exist_ok=True)
    w, h = 64, 32
    rng = np.random.default_rng(20261216)
    img = rng.integers(10, 245, size=(h, w), dtype=np.uint8)

    # 构造 16x16 网格 LUT (5 x 3 节点), 含轻微平移 + 亚像素缩放与旋转扰动
    gw, gh = w // 16 + 1, h // 16 + 1
    lut_q4 = np.zeros((gh, gw, 2), dtype=np.int16)
    for gy in range(gh):
        for gx in range(gw):
            x = min(gx * 16, w - 1)
            y = min(gy * 16, h - 1)
            sx = x * 0.96 + 1.3 + 0.04 * y
            sy = y * 0.97 + 0.7 - 0.03 * x
            lut_q4[gy, gx, 0] = int(np.rint(sx * 16.0))
            lut_q4[gy, gx, 1] = int(np.rint(sy * 16.0))

    px_q4, py_q4 = lut_grid_to_pixel_coords_q4(lut_q4, w, h)
    gold = remap_bilinear_fixed(img, px_q4, py_q4)

    with open(os.path.join(out_dir, "remap_in.hex"), "w") as f:
        for v in img.reshape(-1):
            f.write(f"{int(v):02x}\n")
    with open(os.path.join(out_dir, "remap_px_q4.hex"), "w") as f:
        for v in px_q4.reshape(-1):
            f.write(f"{int(v) & 0xFFFF:04x}\n")
    with open(os.path.join(out_dir, "remap_py_q4.hex"), "w") as f:
        for v in py_q4.reshape(-1):
            f.write(f"{int(v) & 0xFFFF:04x}\n")
    with open(os.path.join(out_dir, "remap_gold.hex"), "w") as f:
        for v in gold.reshape(-1):
            f.write(f"{int(v):02x}\n")
    # 同步导出压缩网格节点 LUT ({sy_q4[15:0], sx_q4[15:0]} 32-bit hex), 供 grid_lut_interp.v 0误差对拍
    with open(os.path.join(out_dir, "grid_lut_nodes.hex"), "w") as f:
        for gy in range(gh):
            for gx in range(gw):
                sx = int(lut_q4[gy, gx, 0]) & 0xFFFF
                sy = int(lut_q4[gy, gx, 1]) & 0xFFFF
                f.write(f"{(sy << 16) | sx:08x}\n")
    return w, h, lut_q4.shape


def _render_synthetic_chessboard_pairs(n_pairs=10, w=640, h=480, board_size=(9, 6), square_mm=25.0):
    """生成带桶形畸变和双目微弱安装偏角的合成棋盘格图像对用于离线自检."""
    cols, rows = board_size
    # 生成高对比度亚光棋盘格纹理 (尺寸 300mm x 225mm)
    tex_scale = 8  # 8 px per mm (anti-aliased high-res texture)
    tw, th = int((cols + 3) * square_mm * tex_scale), int((rows + 3) * square_mm * tex_scale)
    tex = np.full((th, tw), 235, dtype=np.uint8)
    sq_px = int(square_mm * tex_scale)
    off = int(1.5 * square_mm * tex_scale)
    for r in range(rows + 1):
        for c in range(cols + 1):
            if (r + c) % 2 == 0:
                y0, y1 = off + (r - 1) * sq_px, off + r * sq_px
                x0, x1 = off + (c - 1) * sq_px, off + c * sq_px
                if y0 >= 0 and x0 >= 0:
                    tex[y0:y1, x0:x1] = 20
    tex = cv2.GaussianBlur(tex, (5, 5), 1.0)
    corner_off = off - 0.5

    # 3D 棋盘格纹理四角在标定板坐标系下的坐标 (居中于标定板局部原点)
    # 标定板角点在 objp 里从 (0,0,0) 到 ((cols-1)*sq, (rows-1)*sq, 0)
    # 纹理 (x_px, y_px) -> 物理 X = (x_px - off) / tex_scale, Y = (y_px - off) / tex_scale
    u0, v0 = -off / tex_scale, -off / tex_scale
    u1, v1 = (tw - off) / tex_scale, (th - off) / tex_scale
    board_corners_3d = np.array(
        [[u0, v0, 0.0], [u1, v0, 0.0], [u1, v1, 0.0], [u0, v1, 0.0]], dtype=np.float32
    )
    tex_corners_2d = np.array([[0, 0], [tw - 1, 0], [tw - 1, th - 1], [0, th - 1]], dtype=np.float32)

    K_true = np.array([[620.0, 0.0, 322.0], [0.0, 620.0, 238.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    D1_true = np.array([-0.08, 0.02, 0.0, 0.0, 0.0], dtype=np.float64)
    D2_true = np.array([-0.07, 0.015, 0.0, 0.0, 0.0], dtype=np.float64)

    R_cam, _ = cv2.Rodrigues(np.array([0.012, -0.018, 0.008], dtype=np.float64))
    T_cam = np.array([-60.0, 0.4, 0.2], dtype=np.float64).reshape(3, 1)  # 60mm 基线

    # 预计算带畸变投影的逆映射 (先透视投影到无畸变图，再应用真实镜头前向畸变?
    # 用 initUndistortRectifyMap 的反向近似: 直接用 projectPoints 投影稠密纹理网格更精确)
    rng = np.random.default_rng(42)
    left_imgs, right_imgs = [], []

    def project_board_distorted(K, D, rvec, tvec):
        # 在标定板平面上采样足够密的 2D Homography，再对输出像素做畸变模拟:
        # 准确模拟相机拍摄畸变棋盘格: 对理想相机输出像素先去畸变得到射线，再投影到平面!
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
        pts = np.stack([xx.reshape(-1), yy.reshape(-1)], axis=1).reshape(-1, 1, 2)
        norm_pts = cv2.undistortPoints(pts, K, D).reshape(-1, 2)  # (x_n, y_n)
        # 射线 R^T * ([x_n, y_n, 1]^T - t) -> Z_board = 0
        R_m, _ = cv2.Rodrigues(rvec)
        rays = np.concatenate([norm_pts, np.ones((norm_pts.shape[0], 1), dtype=np.float32)], axis=1)
        # 相机坐标系下平面方程: n^T X = d, n = R_m[:,2], X0 = tvec
        n = R_m[:, 2]
        d = float(np.dot(n, tvec.reshape(3)))
        denom = rays @ n
        valid = denom > 1e-3
        scale = np.zeros_like(denom)
        scale[valid] = d / denom[valid]
        X_cam = rays * scale[:, None]
        X_board = (X_cam - tvec.reshape(1, 3)) @ R_m  # R_m^T * (X_cam - t)
        map_x = (X_board[:, 0] * tex_scale + corner_off).reshape(h, w).astype(np.float32)
        map_y = (X_board[:, 1] * tex_scale + corner_off).reshape(h, w).astype(np.float32)
        img = cv2.remap(tex, map_x, map_y, cv2.INTER_CUBIC, borderMode=cv2.BORDER_CONSTANT, borderValue=140)
        return img

    for i in range(n_pairs):
        rx = rng.uniform(-0.48, 0.48)
        ry = rng.uniform(-0.48, 0.48)
        rz = rng.uniform(-0.30, 0.30)
        rvec_l = np.array([rx, ry, rz], dtype=np.float64).reshape(3, 1)
        tvec_l = np.array(
            [rng.uniform(-125, -75), rng.uniform(-75, -45), rng.uniform(420, 680)], dtype=np.float64
        ).reshape(3, 1)

        R_l, _ = cv2.Rodrigues(rvec_l)
        R_r = R_cam @ R_l
        rvec_r, _ = cv2.Rodrigues(R_r)
        tvec_r = R_cam @ tvec_l + T_cam

        im_l = project_board_distorted(K_true, D1_true, rvec_l, tvec_l)
        im_r = project_board_distorted(K_true, D2_true, rvec_r, tvec_r)
        left_imgs.append(im_l)
        right_imgs.append(im_r)

    return left_imgs, right_imgs


def main():
    parser = argparse.ArgumentParser(description="双目棋盘格标定与压缩 LUT 生成/自检")
    parser.add_argument("--self-test", action="store_true", help="运行合成棋盘格全流程自检并导出测试向量")
    parser.add_argument("--vectors-dir", default=os.path.join(os.path.dirname(__file__), "vectors"))
    args = parser.parse_args()

    if args.self_test:
        print("[calib_and_lut] 1. 生成 10 组带镜头畸变与 60mm 基线双目合成棋盘格 (640x480)...")
        l_imgs, r_imgs = _render_synthetic_chessboard_pairs()
        res = calibrate_stereo_pairs(l_imgs, r_imgs)
        print(
            f"[calib_and_lut] 2. 标定结果: valid_pairs={res['valid_pairs']}, "
            f"rmsL={res['rms_left']:.4f} px, rmsR={res['rms_right']:.4f} px, "
            f"stereo_rms={res['stereo_rms']:.4f} px"
        )
        print(
            f"[calib_and_lut]    竖直极线残差: mean={res['vertical_residual_mean_px']:.4f} px, "
            f"p95={res['vertical_residual_p95_px']:.4f} px, max={res['vertical_residual_max_px']:.4f} px"
        )
        print(
            f"[calib_and_lut]    标定外参: baseline={res['baseline_mm']:.3f} mm (真值 60.000), "
            f"fx_rect={res['fx_rect']:.2f} px"
        )
        assert res["stereo_rms"] < 0.25, f"stereo_rms too high: {res['stereo_rms']}"
        assert res["vertical_residual_mean_px"] < 0.25, "vertical residual exceeded 0.25 px"

        # 验证 16x16 压缩网格 LUT 精度 vs OpenCV cv2.remap
        ref_cv = cv2.remap(l_imgs[0], res["mapx_l"], res["mapy_l"], cv2.INTER_LINEAR)
        fix_fpga = remap_from_compressed_lut_fixed(l_imgs[0], res["lut_l_q4"])
        # 剔除边界 4px 无效边缘区后比对
        mae = float(np.mean(np.abs(ref_cv[8:-8, 8:-8].astype(np.float32) - fix_fpga[8:-8, 8:-8].astype(np.float32))))
        lut_bytes = pack_dual_lut_bytes(res["lut_l_q4"], res["lut_r_q4"])
        print(
            f"[calib_and_lut] 3. 16x16 压缩 LUT 尺寸={res['lut_l_q4'].shape[:2]} "
            f"(双目总字节={len(lut_bytes)} B), vs cv2.remap MAE={mae:.4f} 灰度级"
        )
        assert mae < 1.5, f"Fixed-point compressed LUT error too high: {mae}"

        w, h, lshape = export_remap_test_vectors(args.vectors_dir)
        print(f"[calib_and_lut] 4. 已导出 Remap Verilog 测试向量 ({w}x{h}, grid={lshape[:2]}) -> {args.vectors_dir}")
        print("[calib_and_lut] PASS")
    else:
        parser.print_help()


if __name__ == "__main__":
    main()
