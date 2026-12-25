#!/usr/bin/env python3
"""
capture_calib_pairs.py — 盘古 200 双目棋盘格实拍与 OpenCV 真实内外参标定工具

操作流程：
  - 按 Enter ：抓取当前 4 帧平均双目对并检测棋盘格角点（双目同时检出才计入有效标定对）
  - 输入 c   ：用已采集的所有有效对执行 OpenCV stereoCalibrate + stereoRectify，保存 calib_real.json
  - 输入 q   ：退出
"""
import argparse
import json
import site
import sys
import time
from pathlib import Path

import numpy as np
if site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())
import cv2

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "software/host_pc"))
import dual_ov5640_serial as dos


def flush_serial_rx(ser, parser):
    parser.buf.clear()
    if getattr(ser, "handle", None):
        dos._k32.PurgeComm(ser.handle, dos.PURGE_RXCLEAR)


def grab_avg_pair(ser, parser, n_avg: int = 4, timeout_s: float = 8.0):
    flush_serial_rx(ser, parser)
    frames = []
    t0 = time.monotonic()
    while len(frames) < n_avg and (time.monotonic() - t0) < timeout_s:
        chunk = ser.read(16384)
        if not chunk:
            continue
        for fr in parser.feed(chunk):
            frames.append(fr)
            if len(frames) >= n_avg:
                break
    if not frames:
        return None, None, None
    l_img = np.clip(np.rint(np.mean([f["cam1"].astype(np.float32) for f in frames], axis=0)), 0, 255).astype(np.uint8)
    r_img = np.clip(np.rint(np.mean([f["cam2"].astype(np.float32) for f in frames], axis=0)), 0, 255).astype(np.uint8)
    return l_img, r_img, frames[-1]


def _run_clean_calib(obj_pts, img_pts_l, img_pts_r, im_sz, criteria):
    """Two-pass clean stereo calibration: auto-prunes high-reprojection outlier frames before stereoCalibrate."""
    rms_l, K1, D1, rv1, tv1 = cv2.calibrateCamera(obj_pts, img_pts_l, im_sz, None, None)
    rms_r, K2, D2, rv2, tv2 = cv2.calibrateCamera(obj_pts, img_pts_r, im_sz, None, None)
    good = []
    for k in range(len(obj_pts)):
        p1, _ = cv2.projectPoints(obj_pts[k], rv1[k], tv1[k], K1, D1)
        p2, _ = cv2.projectPoints(obj_pts[k], rv2[k], tv2[k], K2, D2)
        e1 = float(np.sqrt(np.mean(np.sum((img_pts_l[k] - p1) ** 2, axis=2))))
        e2 = float(np.sqrt(np.mean(np.sum((img_pts_r[k] - p2) ** 2, axis=2))))
        if max(e1, e2) <= 0.70:
            good.append(k)
    if len(good) >= 8 and len(good) < len(obj_pts):
        print(f"  [FILTER] 自动剔除 {len(obj_pts) - len(good)} 组高重投影异常帧，保留 {len(good)} 组高质量帧标定...")
        obj_pts = [obj_pts[k] for k in good]
        img_pts_l = [img_pts_l[k] for k in good]
        img_pts_r = [img_pts_r[k] for k in good]
        rms_l, K1, D1, _, _ = cv2.calibrateCamera(obj_pts, img_pts_l, im_sz, None, None)
        rms_r, K2, D2, _, _ = cv2.calibrateCamera(obj_pts, img_pts_r, im_sz, None, None)

    rms_s, K1, D1, K2, D2, R, T, E, F = cv2.stereoCalibrate(
        obj_pts, img_pts_l, img_pts_r, K1, D1, K2, D2, im_sz,
        criteria=criteria, flags=cv2.CALIB_FIX_INTRINSIC,
    )
    R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(K1, D1, K2, D2, im_sz, R, T, alpha=0)
    return len(obj_pts), rms_l, rms_r, rms_s, K1, D1, K2, D2, R, T, E, F, R1, R2, P1, P2, Q


def main():
    ap = argparse.ArgumentParser(description="双目棋盘格实拍与标定")
    ap.add_argument("--port", default="COM9")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--cols", type=int, default=9, help="棋盘格内部角点列数")
    ap.add_argument("--rows", type=int, default=6, help="棋盘格内部角点行数")
    ap.add_argument("--square-mm", type=float, default=24.0, help="单个棋盘格方格边长(mm)")
    ap.add_argument("--out-dir", default=str(ROOT / "verification/board_test_kit" / "results" / "03_calib_pairs"))
    args = ap.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    pattern = (args.cols, args.rows)
    objp = np.zeros((args.rows * args.cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:args.cols, 0:args.rows].T.reshape(-1, 2) * float(args.square_mm)
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-4)

    ser = dos.Win32Serial(args.port, args.baud, timeout_ms=200)
    parser = dos.DualOV5640Parser()
    obj_pts, img_pts_l, img_pts_r = [], [], []
    idx = 0

    print(f"[CALIB] 已连接 {args.port}@{args.baud} | 棋盘格 {args.cols}x{args.rows}, 方格={args.square_mm}mm")
    print("提示：摆好棋盘格后按 [Enter] 拍摄；拍满 15~25 组后输入 c 计算标定；输入 q 退出。")

    try:
        while True:
            cmd = input(f"\n[已有效采集 {len(obj_pts)} 组] 按 Enter 拍摄 / c 标定 / q 退出 > ").strip().lower()
            if cmd == "q":
                break
            if cmd == "c":
                if len(obj_pts) < 8:
                    print("有效标定对少于 8 组，请继续拍摄！")
                    continue
                im_sz = (dos.IMG_W, dos.IMG_H)
                n_used, rms_l, rms_r, rms_s, K1, D1, K2, D2, R, T, E, F, R1, R2, P1, P2, Q = _run_clean_calib(
                    obj_pts, img_pts_l, img_pts_r, im_sz, criteria
                )
                baseline_mm = float(np.linalg.norm(T))
                cal_out = {
                    "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                    "image_size_captured": [dos.IMG_W, dos.IMG_H],
                    "scale_to_vga_640x480": 4.0,
                    "scale_to_720p_1280x720": 8.0,
                    "square_mm": float(args.square_mm),
                    "valid_pairs": n_used,
                    "rms_left_px": round(float(rms_l), 4),
                    "rms_right_px": round(float(rms_r), 4),
                    "rms_stereo_px": round(float(rms_s), 4),
                    "baseline_mm": round(baseline_mm, 3),
                    "fx_160": round(float(P1[0, 0]), 4),
                    "fy_160": round(float(P1[1, 1]), 4),
                    "cx_160": round(float(P1[0, 2]), 4),
                    "cy_160": round(float(P1[1, 2]), 4),
                    "d_cx_160": round(float(P1[0, 2] - P2[0, 2]), 4),
                    "K1": K1.tolist(), "D1": D1.tolist(),
                    "K2": K2.tolist(), "D2": D2.tolist(),
                    "R": R.tolist(), "T_mm": T.ravel().tolist(),
                    "R1": R1.tolist(), "R2": R2.tolist(),
                    "P1": P1.tolist(), "P2": P2.tolist(), "Q": Q.tolist(),
                }
                p_cal = out_dir / "calib_real.json"
                p_cal.write_text(json.dumps(cal_out, indent=2), encoding="utf-8")
                print(f"\n[CALIB DONE] pairs={n_used} rms_stereo={rms_s:.4f}px | B={baseline_mm:.2f}mm | fx(160)={P1[0,0]:.2f} (VGA约{P1[0,0]*4:.1f})")
                print(f"标定文件已保存: {p_cal}")
                continue

            l_img, r_img, meta = grab_avg_pair(ser, parser, n_avg=4)
            if l_img is None:
                print("抓取超时，请重试。")
                continue
            ok_l, c_l = cv2.findChessboardCorners(l_img, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)
            if not ok_l:
                ok_l, c_l = cv2.findChessboardCornersSB(l_img, pattern, cv2.CALIB_CB_NORMALIZE_IMAGE)
            ok_r, c_r = cv2.findChessboardCorners(r_img, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH + cv2.CALIB_CB_NORMALIZE_IMAGE)
            if not ok_r:
                ok_r, c_r = cv2.findChessboardCornersSB(r_img, pattern, cv2.CALIB_CB_NORMALIZE_IMAGE)
            cv2.imwrite(str(out_dir / f"raw_{idx:02d}_L.png"), l_img)
            cv2.imwrite(str(out_dir / f"raw_{idx:02d}_R.png"), r_img)
            vis_l = cv2.cvtColor(l_img, cv2.COLOR_GRAY2BGR)
            vis_r = cv2.cvtColor(r_img, cv2.COLOR_GRAY2BGR)
            if ok_l:
                cv2.drawChessboardCorners(vis_l, pattern, c_l, True)
            if ok_r:
                cv2.drawChessboardCorners(vis_r, pattern, c_r, True)
            cv2.imwrite(str(out_dir / "latest_calib_preview.png"), np.hstack([vis_l, vis_r]))
            idx += 1
            if ok_l and ok_r:
                c_l = cv2.cornerSubPix(l_img, c_l, (5, 5), (-1, -1), criteria)
                c_r = cv2.cornerSubPix(r_img, c_r, (5, 5), (-1, -1), criteria)
                vl = c_l[args.cols - 1, 0] - c_l[0, 0]
                vr = c_r[args.cols - 1, 0] - c_r[0, 0]
                dot = float(np.dot(vl, vr) / (np.linalg.norm(vl) * np.linalg.norm(vr) + 1e-9))
                std_dy = float(np.std(c_l[:, 0, 1] - c_r[:, 0, 1]))
                if dot < 0.98 or std_dy > 0.5:
                    print(f"  [SKIP] 左右角点顺序翻转或畸变异常 (dot={dot:+.2f}, std_dy={std_dy:.2f})，自动丢弃以防标定污染。")
                    continue
                obj_pts.append(objp)
                img_pts_l.append(c_l)
                img_pts_r.append(c_r)
                dy_med = float(np.median(c_l[:, 0, 1] - c_r[:, 0, 1]))
                dx_med = float(np.median(c_l[:, 0, 0] - c_r[:, 0, 0]))
                print(f"  [OK] 双目角点均检出！(第 {len(obj_pts)} 组) median dx={dx_med:+.2f}px, dy={dy_med:+.2f}px")
            else:
                print(f"  [SKIP] 角点未完整检出 (L={ok_l}, R={ok_r})，请调整棋盘格距离/角度使双目完整看到。")
    finally:
        ser.close()


if __name__ == "__main__":
    main()
